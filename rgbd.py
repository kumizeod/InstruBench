"""Metric RGB-D reconstruction, part alignment and held-out checks. SI units."""

import numpy as np, cv2 as cv, trimesh as tm
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from capture import image, save


def depth(folder, v, c):
    z = np.load(folder / (v["name"] + "_z.npy"), allow_pickle=False)
    if (
        list(z.shape[::-1]) != c["resolution"]
        or not np.isfinite(z).all()
        or (z < 0).any()
    ):
        raise ValueError("Depth must be finite, co-registered optical Z in meters")
    return z.astype(np.float32)


def rays(uv, K, T):
    T = np.array(T)
    R = T[:3, :3]
    return -R.T @ T[:3, 3], np.c_[uv, np.ones(len(uv))] @ np.linalg.inv(K).T @ R


def observations(folder, v, mask, c, o):
    z = depth(folder, v, c)
    y, x = np.where((cv.erode(mask, np.ones((5, 5), np.uint8)) > 0) & (z > 0))
    eye, dirs = rays(np.c_[x, y], np.array(c["K"]), v["T"])
    pts = eye + dirs * z[y, x, None]
    if "bounds" in o:
        lo, hi = o["bounds"]
        keep = np.all((pts >= lo) & (pts <= hi), axis=1)
        pts = pts[keep]
        y = y[keep]
        x = x[keep]
    return pts, y, x, z


def fuse(folder, train, c, o):
    from skimage.measure import marching_cubes
    from geometry import project

    if len(train) < 3:
        raise ValueError("Require >=3 training masks")
    if "bounds" not in o:
        samples = []
        for v, mask in train:
            points = observations(folder, v, mask, c, o)[0]
            points = points[points[:, 2] > 0.002]
            if len(points) > 100:
                samples.append(points[:: max(1, len(points) // 4000)])
        if len(samples) < 3:
            raise ValueError("Too little registered depth to infer bounds")
        lo, hi = np.percentile(np.vstack(samples), [0.5, 99.5], axis=0)
        lo -= 0.015
        hi += 0.015
        o["estimated_bounds"] = [lo.tolist(), hi.tolist()]
    else:
        lo, hi = np.array(o["bounds"], float)
    voxel = float(o.get("voxel_m", c["voxel_m"]))
    if not 0.0002 <= voxel <= 0.03:
        raise ValueError("Check voxel_m")
    trunc = max(0.004, 4 * voxel)
    lo = lo - trunc
    hi = hi + trunc
    shape = np.ceil((hi - lo) / voxel).astype(int) + 1
    if np.any(shape < 3) or np.prod(shape) > 32000000:
        raise ValueError("Reduce bounds, split into parts or increase voxel_m")
    K = np.array(c["K"])
    w, h = c["resolution"]
    used = []
    planes = []
    for v, mask in train:
        z = depth(folder, v, c)
        valid = (cv.erode(mask, np.ones((3, 3), np.uint8)) > 0) & (z > 0)
        if valid.sum() < 100:
            continue
        z[~valid] = 0
        planes.append((v, z))
        used.append(v["name"])
    if len(used) < 3:
        raise ValueError("Insufficient coverage")
    sdf = np.ones(shape, np.float32)
    known = np.zeros(shape, bool)
    candidates = None
    if train[0][0].get("mixed"):
        # Only visit cells near observations, where the mesh support check can pass.
        from scipy.ndimage import maximum_filter

        touched = np.zeros(shape, bool)
        for v, z in planes:
            y, x = np.where(z > 0)
            eye, dirs = rays(np.c_[x, y], K, v["T"])
            ijk = np.rint((eye + dirs * z[y, x, None] - lo) / voxel).astype(int)
            ijk = ijk[((ijk >= 0) & (ijk < shape)).all(1)]
            touched[tuple(ijk.T)] = True
        candidates = np.flatnonzero(maximum_filter(touched, size=7))
    count = sdf.size if candidates is None else len(candidates)
    for i in range(0, count, 160000):
        ix = (
            np.arange(i, min(count, i + 160000))
            if candidates is None
            else candidates[i : i + 160000]
        )
        pts = lo + np.array(np.unravel_index(ix, shape)).T * voxel
        total = np.zeros(len(ix))
        weight = np.zeros(len(ix))
        for v, img in planes:
            uv, d = project(pts, v, K)
            x, y = np.rint(uv).astype(np.int64).T
            good = (x >= 0) & (x < w) & (y >= 0) & (y < h) & (d > 0)
            z = img[y.clip(0, h - 1), x.clip(0, w - 1)]
            residual = z - d
            good &= (z > 0) & (residual >= -trunc)
            total[good] += np.minimum(1, residual[good] / trunc)
            weight[good] += 1
        ok = weight >= o.get("min_support", 1)
        known.flat[ix] = ok
        sdf.flat[ix[ok]] = total[ok] / weight[ok]
    # Exclude zero crossings against unknown voxels (unobserved backs).
    sdf[~known] = np.nan
    vertices, faces, *_ = marching_cubes(sdf, 0, allow_degenerate=False)
    valid = np.isfinite(vertices).all(1)
    faces = faces[valid[faces].all(1)]
    if len(faces) < 50:
        raise ValueError("Insufficient observed surface")
    mesh = tm.Trimesh(
        vertices=lo + np.nan_to_num(vertices) * voxel,
        faces=faces[:, ::-1],
        process=False,
    )
    mesh.remove_unreferenced_vertices()
    # Reject free-space crossings near silhouettes using training measurements only.
    samples = []
    for v, z in planes:
        y, x = np.where(z > 0)
        stride = max(1, len(y) // 150000)
        y, x = y[::stride], x[::stride]
        eye, dirs = rays(np.c_[x, y], K, v["T"])
        samples.append(eye + dirs * z[y, x, None])
    tree = cKDTree(np.vstack(samples))
    dist = tree.query(mesh.vertices, k=3)[0][:, 2]
    threshold = o.get("support_radius_m", max(0.002, voxel * 1.15))
    supported = (dist[mesh.faces] <= threshold).all(1)
    o["removed_fraction"] = float(1 - supported.mean())
    mesh.update_faces(supported)
    mesh.remove_unreferenced_vertices()
    if not len(mesh.faces):
        raise ValueError("No supported surface. Inspect coverage or support_radius_m.")
    if train[0][0].get("mixed"):
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import connected_components

        f = mesh.faces
        graph = coo_matrix(
            (np.ones(f.size), (f.ravel(), np.roll(f, 1, axis=1).ravel())),
            shape=(len(mesh.vertices),) * 2,
        )
        _, ids = connected_components(graph, directed=False)
        sizes = np.bincount(ids)
        accepted = sizes >= 36
        if o.get("display_cleanup"):
            main = mesh.vertices[ids == sizes.argmax()]
            # Keep interior disconnected details, reject small floating islands outside the shell.
            inside = (
                (mesh.vertices >= main.min(0) - voxel)
                & (mesh.vertices <= main.max(0) + voxel)
            ).all(1)
            accepted &= (np.bincount(ids, weights=inside) >= 0.95 * sizes) | (
                sizes > 500
            )
        mesh.update_faces(accepted[ids[f[:, 0]]])
        mesh.remove_unreferenced_vertices()
        if not len(mesh.faces):
            raise ValueError("No connected surface")
    if o.get("display_cleanup") and train[0][0].get("mixed"):
        o["appearance"] = finish_display(mesh, planes, K, voxel)
    return mesh, used


def finish_display(mesh, planes, K, voxel):
    """Polish the preview only. Require measured surface support across a gap."""
    import networkx as nx
    from geometry import project
    from scipy.sparse import coo_matrix

    def rim_edges():
        counts = np.bincount(mesh.edges_unique_inverse.ravel())
        return mesh.edges[counts[mesh.edges_unique_inverse.ravel()] == 1]

    rim = rim_edges()
    graph = nx.Graph()
    graph.add_edges_from(rim)
    oriented = set(map(tuple, rim))
    vertices = np.asarray(mesh.vertices).copy()
    patches, centers = [], []
    for nodes in nx.connected_components(graph):
        if not 3 <= len(nodes) <= 36 or any(graph.degree[i] != 2 for i in nodes):
            continue
        loop = nx.cycle_basis(graph.subgraph(nodes))[0]
        if (loop[0], loop[1]) not in oriented:
            loop.reverse()
        points = vertices[loop]
        center = points.mean(0)
        offset = points - center
        if np.linalg.norm(offset, axis=1).max() > min(.011, 4 * voxel):
            continue
        _, scales, axes = np.linalg.svd(offset, full_matrices=False)
        # Skip slots, folded edges and non-star-shaped boundaries.
        if scales[1] < .36 * scales[0] or abs(offset @ axes[2]).max() > .65 * voxel:
            continue
        signs = np.cross(offset, np.roll(offset, -1, axis=0)) @ axes[2]
        if not (np.all(signs > 1e-12) or np.all(signs < -1e-12)):
            continue
        patches.append(loop)
        centers.append(center)
    added = []
    if centers:
        hits = np.zeros(len(centers), int)
        recess = np.zeros(len(centers), bool)
        for view, depth_map in planes:
            uv, z = project(np.asarray(centers), view, K)
            x, y = np.rint(uv).astype(int).T
            h, w = depth_map.shape
            valid = (z > 0) & (x >= 0) & (x < w) & (y >= 0) & (y < h)
            measured = depth_map[y.clip(0,h-1), x.clip(0,w-1)]
            valid &= measured > 0
            hits += valid & (abs(measured-z) < max(.003, 1.5*voxel))
            recess |= valid & (measured-z > max(.006, 2*voxel))
        faces = []
        for i in np.flatnonzero((hits >= 2) & ~recess):
            loop = patches[i]
            idx = len(vertices) + len(added)
            added.append(centers[i])
            faces.extend((b,a,idx) for a,b in zip(loop, loop[1:] + loop[:1]))
        if faces:
            mesh.vertices = vertices = np.vstack([vertices, added])
            mesh.faces = np.vstack([mesh.faces, faces])
    # A bounded normal displacement reduces speckle without rounding sharp edges.
    rim = rim_edges()
    a,b = mesh.edges.T
    adj = coo_matrix((np.ones(len(a)), (a,b)), shape=(len(vertices),)*2).tocsr()
    degree = np.maximum(1, np.asarray(adj.sum(axis=1)).ravel())
    normals = mesh.vertex_normals
    smooth = np.linalg.norm(adj @ normals, axis=1) > .93 * degree
    smooth[rim.ravel()] = False
    delta = (adj @ vertices) / degree[:,None] - vertices
    step = np.clip(.55 * (delta * normals).sum(1), -.3*voxel, .3*voxel)
    mesh.vertices = vertices + (smooth * step)[:,None] * normals
    return dict(filled_loops=len(added), open_edges=len(rim), display_only=True)


def ray_scene(m):
    import open3d as od

    sc = od.t.geometry.RaycastingScene()
    sc.add_triangles(
        od.core.Tensor(np.array(m.vertices, np.float32)),
        od.core.Tensor(np.array(m.faces, np.uint32)),
    )
    return sc


def refine_pose(folder, train, c, o, world):
    # Keep the manufactured shape rigid. Hinge and slide coordinates are in world space.
    observations_xyz = [
        observations(folder, v, mask, c, o)[0][::5] for v, mask in train
    ]
    pts = np.vstack(observations_xyz)
    if len(pts) < 200:
        raise ValueError("Insufficient observed surface for ICP")
    pts = pts[:: max(1, len(pts) // 20000)]
    sc = ray_scene(world)
    F = np.eye(4)
    pivot = np.array(o.get("xyz", [0, 0, 0]), float)
    joint = o.get("joint")
    q = 0.0
    if joint:
        axis = np.array(joint["axis"], float)
        axis /= np.linalg.norm(axis)
        pivot = np.array(joint["pivot"], float)
        if joint["type"] not in ("hinge", "slide") or not np.isfinite(axis).all():
            raise ValueError("Invalid axis or joint")
    history = []
    for i in range(30):
        pts0 = (pts - F[:3, 3]) @ F[:3, :3]
        corr = sc.compute_closest_points(pts0.astype(np.float32))
        target = corr["points"].numpy() @ F[:3, :3].T + F[:3, 3]
        normals = corr["primitive_normals"].numpy() @ F[:3, :3].T
        delta = target - pts
        dist = np.linalg.norm(delta, axis=1)
        sigma = float(o.get("sigma_m", 0.012))
        keep = dist < 3 * sigma
        if keep.sum() < 150:
            raise ValueError("Initial pose too far from observed surface")
        n = normals[keep]
        p = target[keep]
        r = np.sum(delta[keep] * n, axis=1)
        back = cKDTree(pts).query(p)[0]
        w = np.exp(-(dist[keep] ** 2 + back**2) / (2 * sigma**2)) / np.sqrt(
            1 + (r / 0.003) ** 2
        )
        J = np.c_[n, np.cross(p - pivot, n)]
        if joint:
            J = (J[:, 3:] @ axis if joint["type"] == "hinge" else n @ axis)[:, None]
        elif o.get("upright", True):
            J = J[:, [0, 1, 2, 5]]
        H = J.T @ (w[:, None] * J)
        if np.linalg.matrix_rank(H, tol=1.0e-8) < len(H):
            raise ValueError("Part pose underconstrained")
        step = np.linalg.solve(
            H + 0.01 * np.diag(np.diag(H)) + np.eye(len(H)) * 1e-9, -J.T @ (w * r)
        )
        if joint:
            limit = 0.05 if joint["type"] == "hinge" else 0.005
            q2 = float(np.clip(q + np.clip(step[0], -limit, limit), *joint["limits"]))
            u = axis * (q2 - q)
            q = q2
            t, rot = (np.zeros(3), u) if joint["type"] == "hinge" else (u, np.zeros(3))
        else:
            t = step[:3]
            rot = step[3:] if len(step) == 6 else np.array([0.0, 0.0, step[3]])
            t = t / max(1, np.linalg.norm(t) / 0.005)
            rot = rot / max(1, np.linalg.norm(rot) / 0.05)
        R = Rotation.from_rotvec(rot).as_matrix()
        A = np.eye(4)
        A[:3, :3] = R
        A[:3, 3] = pivot + t - R @ pivot
        F = A @ F
        history.append(float(1000 * np.median(dist)))
        if np.linalg.norm(t) + np.linalg.norm(rot) < 1.0e-6:
            break
    if history[-1] > history[0] + 0.1:
        raise ValueError("ICP deteriorated, check initial pose")
    o["xyz"] = (F[:3, :3] @ o.get("xyz", [0, 0, 0]) + F[:3, 3]).tolist()
    o["rpy"] = (
        Rotation.from_matrix(
            F[:3, :3] @ Rotation.from_euler("xyz", o.get("rpy", [0] * 3)).as_matrix()
        )
        .as_euler("xyz")
        .tolist()
    )
    world.apply_transform(F)
    return dict(
        median_trace_mm=history,
        relative_joint=q if joint else None,
        transform=F.tolist(),
    )


def check_depth(m, folder, data, c, o, qa):
    sc = ray_scene(m)
    out = {}
    for v, mask in data:
        # Do not crop holdout observations to the fitted bounding box.
        gt = depth(folder, v, c)
        y, x = np.where(mask > 0)
        eye, dirs = rays(np.c_[x, y], np.array(c["K"]), v["T"])
        z = sc.cast_rays(
            np.c_[np.broadcast_to(eye, dirs.shape), dirs].astype(np.float32)
        )["t_hit"].numpy()
        valid = gt[y, x] > 0
        ok = np.isfinite(z) & valid
        rec = dict(
            mask_pixels=len(x),
            sensor_valid=float(valid.mean()),
            paired_coverage=float(ok.mean()),
            paired_pixels=int(ok.sum()),
        )
        heat = np.zeros((*gt.shape, 3), np.uint8)
        heat[y, x] = [100, 100, 100]
        heat[y[valid], x[valid]] = [255, 0, 255]
        if ok.any():
            d = (z[ok] - gt[y[ok], x[ok]]) * 1000
            rec.update(
                median_abs_mm=float(np.median(abs(d))),
                p95_abs_mm=float(np.percentile(abs(d), 95)),
                bias_mm=float(np.mean(d)),
                within_1mm_fraction=float(np.mean(abs(d) <= 1)),
            )
            heat[y[ok], x[ok]] = cv.applyColorMap(
                np.uint8(np.clip(abs(d) * 25.5, 0, 255)), cv.COLORMAP_TURBO
            ).reshape(-1, 3)
        limit = c.get("review_mm", 1)
        rec["review"] = (
            "insufficient coverage"
            if ok.mean() < 0.85
            else (
                "inspect calibration or rescan"
                if rec["p95_abs_mm"] > limit
                else "within depth consistency target"
            )
        )
        cv.imwrite(str(qa / (o["id"] + "_" + v["name"] + "_depth.png")), heat)
        out[v["name"]] = rec
    return out
