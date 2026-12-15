"""Offline, bounded registration for mixed RGB-D tabletop captures. Metres, Z up."""

import re
import numpy as np
import cv2 as cv
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from capture import D, markers, solve, image, save, read


def manual(root):
    fields = {}
    for p in sorted(root.glob("*.md")):
        if p.stat().st_size > 200000:
            continue
        for line in p.read_text(encoding="utf-8-sig", errors="replace").splitlines():
            row = [x.strip() for x in line.split("|")]
            if len(row) < 5 or not re.fullmatch(r"`[a-z_]{3,64}`", row[1]):
                continue
            key = row[1].strip("`")
            unit = (
                "mm"
                if "mm" in row[3]
                else "deg" if "circ" in row[3] else "count" if row[3] == "个" else None
            )
            nums = re.findall(r"-?\d+(?:\.\d+)?", row[2])
            if unit and len(nums) == 1:
                fields[key] = dict(
                    value=float(nums[0]),
                    unit=unit,
                    approx="approx" in row[2],
                    source=p.name,
                    context=" ".join(row[4:])[:160],
                )
    return fields


def tr(P, A):
    return P @ A[:3, :3].T + A[:3, 3]


def rigid(P, Q):
    x = P.mean(0)
    y = Q.mean(0)
    u, _, vt = np.linalg.svd((P - x).T @ (Q - y))
    R = vt.T @ np.diag([1.0, 1.0, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
    A = np.eye(4)
    A[:3, :3] = R
    A[:3, 3] = y - R @ x
    return A


def anchor(im, z, c, K):
    try:
        v = solve(im, c)
        return np.linalg.inv(v.pop("T")), v
    except ValueError:
        pass
    corners, ids, _ = cv.aruco.ArucoDetector(D).detectMarkers(im)
    known = markers(c)
    pairs = [
        (a[0], known[int(k)])
        for a, k in zip(corners, np.ravel(ids))
        if k is not None and int(k) in known
    ]
    if len(pairs) != 1:
        return None, None
    uv, target = pairs[0]
    mask = np.zeros_like(z, np.uint8)
    cv.fillConvexPoly(mask, np.rint(0.84 * uv + 0.16 * uv.mean(0)).astype(np.int32), 1)
    y, x = np.where((mask > 0) & (z > 0))
    if len(x) < 100 or len(x) < 0.45 * mask.sum():
        return None, None
    inv = np.linalg.inv(K)
    A = np.c_[x, y, np.ones(len(x))] @ inv.T
    depths = z[y, x]
    keep = np.ones(len(x), bool)
    for gate in [0.03, 0.012, 0.006, 0.005]:
        if keep.sum() < 60:
            return None, None
        normal = np.linalg.lstsq(A[keep], 1 / depths[keep], rcond=None)[0]
        keep = np.abs(1 / np.maximum(A @ normal, 0.01) - depths) < gate
    if keep.mean() < 0.7:
        return None, None
    rays = np.c_[uv, np.ones(4)] @ inv.T
    pts = rays / (rays @ normal)[:, None]
    X = rigid(pts, target)
    if X[2, 3] < 0.025 or np.linalg.norm(tr(pts, X) - target, axis=1).max() > 0.012:
        return None, None
    pix = tr(target, np.linalg.inv(X)) @ K.T
    err = np.linalg.norm(pix[:, :2] / pix[:, 2:] - uv, axis=1)
    if err.max() > 6:
        return None, None
    return X, dict(
        tags=1,
        tag_rms_px=float(np.sqrt(np.mean(err**2))),
        plane_support=float(keep.mean()),
    )


def features(im, z, xyz):
    mask = (z > 0) & (
        (
            cv.dilate(z, np.ones((3, 3), np.uint8))
            - cv.erode(z, np.ones((3, 3), np.uint8))
        )
        < 0.018
    )
    keys, desc = cv.SIFT_create(
        nfeatures=1900, contrastThreshold=0.009
    ).detectAndCompute(cv.cvtColor(im, cv.COLOR_BGR2GRAY), mask.astype("uint8") * 255)
    if not keys:
        return None
    x, y = np.rint([k.pt for k in keys]).astype(int).T
    return xyz[y, x], desc


def match(a, b, rng):
    if a is None or b is None or min(len(a[0]), len(b[0])) < 12:
        return
    matcher = cv.BFMatcher()
    pairs = matcher.knnMatch(a[1], b[1], k=2)
    good = {m.trainIdx: m.queryIdx for m, n in pairs if m.distance < 0.78 * n.distance}
    if len(good) < 10:
        return
    P = a[0][list(good.values())]
    Q = b[0][list(good)]
    best = []
    for _ in range(100):
        idx = rng.choice(len(P), 3, replace=False)
        A = rigid(P[idx], Q[idx])
        use = np.flatnonzero(np.linalg.norm(tr(P, A) - Q, axis=1) < 0.009)
        if len(use) > len(best):
            best = use
    if len(best) < 9 or len(best) < 0.25 * len(P):
        return
    if np.linalg.svd(P[best] - P[best].mean(0), compute_uv=False)[1] < 0.045:
        return
    return rigid(P[best], Q[best]), len(best)


def cloud(xyz, z):
    dy, dx = np.gradient(xyz, axis=(0, 1))
    n = np.cross(dx, dy)
    mag = np.linalg.norm(n, axis=2)
    valid = (
        (z > 0)
        & (mag > 1e-9)
        & (np.maximum(np.linalg.norm(dx, axis=2), np.linalg.norm(dy, axis=2)) < 0.009)
    )
    y, x = np.where(valid[::4, ::4])
    y *= 4
    x *= 4
    return xyz[y, x], n[y, x] / mag[y, x, None]


def subset(data, X, box):
    P, N = data
    p = tr(P, X)
    ok = np.all((p > box[0]) & (p < box[1]), axis=1)
    return p[ok], N[ok] @ X[:3, :3].T


def optimize(poses, clouds, quality, box):
    # Joint robust point-to-plane updates. Tag priors limit drift in flat regions.
    keys = list(poses)
    base = {k: v.copy() for k, v in poses.items()}
    count = len(keys)
    for radius in [0.026, 0.02, 0.015, 0.011, 0.009, 0.008]:
        pts = [subset(clouds[k], poses[k], box) for k in keys]
        trees = [cKDTree(p) for p, n in pts]
        H = np.zeros((6 * count,) * 2)
        b = np.zeros(6 * count)
        for i, (P, N) in enumerate(pts):
            P = P[::3]
            N = N[::3]
            for j in range(i):
                Q, M = pts[j]
                if min(len(P), len(Q)) < 100:
                    continue
                dist, idx = trees[j].query(P, distance_upper_bound=radius)
                use = np.flatnonzero(dist < radius)
                use = use[(N[use] * M[idx[use]]).sum(1) > 0.82]
                if len(use) < 65:
                    continue
                pt = P[use]
                n = M[idx[use]]
                d = ((pt - Q[idx[use]]) * n).sum(1)
                w = np.minimum(1, 0.004 / (np.abs(d) + 1e-8))
                J = np.c_[np.cross(pt, n), n]
                J = np.c_[J, -J]
                ix = np.r_[6 * i : 6 * i + 6, 6 * j : 6 * j + 6]
                H[np.ix_(ix, ix)] += J.T @ (w[:, None] * J)
                b[ix] -= J.T @ (d * w)
        for i, k in enumerate(keys):
            sl = slice(6 * i, 6 * i + 6)
            delta = base[k] @ np.linalg.inv(poses[k])
            reg = np.array([1.2] * 3 + [25.0] * 3) * (
                3 if quality[k]["tags"] >= 2 else 1
            )
            H[sl, sl] += np.diag(reg)
            b[sl] += (
                reg
                * np.r_[Rotation.from_matrix(delta[:3, :3]).as_rotvec(), delta[:3, 3]]
            )
        for k, v in zip(keys, np.linalg.solve(H, b).reshape(-1, 6)):
            A = np.eye(4)
            A[:3, :3] = Rotation.from_rotvec(v[:3]).as_matrix()
            A[:3, 3] = v[3:]
            move = A @ poses[k] @ np.linalg.inv(base[k])
            if (
                np.linalg.norm(move[:3, 3]) < 0.04
                and Rotation.from_matrix(move[:3, :3]).magnitude() < 0.1
            ):
                poses[k] = A @ poses[k]
    return poses


def register_mixed(root, c, folder):
    K = np.array(c["K"], float)
    w, h = c["resolution"]
    source = sorted((root / "raw").glob("view*.png"))
    if not source or {p.stem for p in source} != {
        p.stem[:-2] for p in (root / "raw").glob("view*_z.npy")
    }:
        raise ValueError("RGB 和深度必须逐帧配对")
    if len(source) > 96 or w * h > 5000000 or len(source) * w * h > 90000000:
        raise ValueError("混合配准包过大，请减少视角或分辨率")
    fields = manual(root)

    def prior(key, default):
        spec = fields.get(key, {})
        return (
            spec["value"] / 1000
            if spec.get("unit") == "mm" and 50 < spec["value"] < 2000
            else default
        )

    width = prior("overall_width", 0.45)
    length = prior("overall_depth", 0.65)
    center = np.mean(list(c["tags"].values()), axis=0)
    box = np.array(
        [
            [-width / 2 - 0.038, -length / 2 - 0.115, 0.012],
            [width / 2 + 0.038, length / 2 + 0.035, max(0.65, length + 0.12)],
        ]
    )
    box[:, :2] += center
    inv = np.linalg.inv(K)
    dirs = (
        np.dstack(list(np.meshgrid(np.arange(w), np.arange(h))) + [np.ones((h, w))])
        @ inv.T
    )
    maps = cv.initUndistortRectifyMap(
        K, np.array(c["dist"], float), None, K, (w, h), cv.CV_32FC1
    )
    poses = {}
    quality = {}
    clouds = {}
    feats = {}
    test = {}
    reject = {}
    holds = set(c.get("holdout", []))
    rng = np.random.default_rng(135)
    for file in source:
        k = file.stem
        im = image(file)
        z = np.load(file.with_name(k + "_z.npy"), allow_pickle=False)
        if (
            im.shape[:2] != z.shape
            or z.shape != (h, w)
            or z.dtype != np.float32
            or not np.isfinite(z).all()
            or z.min() < 0
            or z.max() > 30
        ):
            raise ValueError("RGB-D pair invalid: " + k)
        im = cv.remap(im, *maps, cv.INTER_LINEAR)
        z = cv.remap(z, *maps, cv.INTER_NEAREST)
        # Near detail samples are candidates only, never used to initialize tag anchors.
        z[z > c.get("far_m", 2)] = 0
        z[z < min(0.12, c.get("near_m", 0.26))] = 0
        if not z.any() or np.median(z[z > 0]) > 0.38 or k in holds:
            z[z < c.get("near_m", 0.26)] = 0
        X, info = anchor(im, z, c, K)
        if not cv.imwrite(str(folder / file.name), im):
            raise IOError(file.name)
        np.save(folder / (k + "_z.npy"), z)
        xyz = dirs * z[:, :, None]
        clouds[k] = cloud(xyz, z)
        if X is not None:
            quality[k] = info
            (test if k in holds else poses)[k] = X
        if k not in holds:
            feats[k] = features(im, z, xyz)
    if not holds:
        reliable = [k for k in poses if quality[k]["tags"] > 1]
        if not reliable:
            raise ValueError("需一个双码验收视角")
        k = reliable[-1]
        test[k] = poses.pop(k)
        holds.add(k)
        feats.pop(k)
        c["holdout"] = [k]
    if set(test) != holds or len(poses) < 3:
        raise ValueError("定位成功的训练或独立验收视角不足")
    originals = list(poses)
    # Allow one extra hop from a detail to a registered transition shot.
    for hop in range(2):
        for k in feats:
            if k in poses:
                continue
            best = 0
            for other in originals:
                fit = match(feats[k], feats[other], rng)
                if not fit:
                    continue
                A, n = fit
                X = poses[other] @ A
                if X[2, 3] < 0.02:
                    continue
                near, _ = subset(clouds[other], poses[other], box)
                pts, _ = subset(clouds[k], X, box)
                if min(len(pts), len(near)) < 160:
                    continue
                ratio = float((cKDTree(near).query(pts)[0] < 0.011).mean())
                if ratio > 0.32 and n * ratio > best:
                    best = n * ratio
                    poses[k] = X
                    quality[k] = dict(
                        tags=0, tag_rms_px=None, matched=other, inliers=n, overlap=ratio
                    )
            if best:
                reject.pop(k, None)
            if not best:
                reject[k] = "Insufficient RGB-D matches"
        originals = [
            k for k in poses if not quality[k]["tags"] and quality[k].get("hop", 0) == 0
        ]
        for k in originals:
            quality[k]["hop"] = hop + 1
    poses = optimize(poses, clouds, quality, box)
    # Recover the common tabletop after unconstrained fine registration.
    level = table_transform(poses, clouds, box)
    poses = {k: level @ v for k, v in poses.items()}
    for k in test:
        test[k] = table_transform({k: test[k]}, clouds, box) @ test[k]
    trees = {k: cKDTree(subset(clouds[k], X, box)[0]) for k, X in poses.items()}
    # Robust lateral envelope learned from training views, excluding the tabletop.
    core = np.vstack([t.data[::5] for t in trees.values()])
    core = core[(core[:, 2] > 0.07) & (core[:, 2] < 0.27)]
    if len(core) > 500:
        left, right = np.percentile(core[:, 0], [1, 99])
        if 0.8 * width < right - left < 1.18 * width:
            box[0, 0] = max(box[0, 0], left - 0.006)
            box[1, 0] = min(box[1, 0], right + 0.006)
    output = []
    gains = {}
    for k, X in sorted({**poses, **test}.items()):
        P, _ = subset(clouds[k], X, box)
        if len(P) < 140:
            reject[k] = "Too little foreground"
            continue
        if k not in test:
            dist = np.min(
                [
                    t.query(P, distance_upper_bound=0.025)[0]
                    for j, t in trees.items()
                    if j != k
                ],
                axis=0,
            )
            support = float((dist < 0.01).mean())
            quality[k]["support_10mm"] = support
            if support < 0.48:
                reject[k] = "Low cross-view support %.3f" % support
                continue
        z = np.load(folder / (k + "_z.npy"), allow_pickle=False)
        world = tr(dirs * z[:, :, None], X)
        mask = (z > 0) & np.all((world > box[0]) & (world < box[1]), axis=2)
        # Suppress depth discontinuities and isolated cables around the base.
        clean = cv.morphologyEx(
            mask.astype("uint8"), cv.MORPH_OPEN, np.ones((3, 3), np.uint8)
        )
        mask &= cv.dilate(clean, np.ones((3, 3), np.uint8)) > 0
        n, labels, stats, _ = cv.connectedComponentsWithStats(mask.astype(np.uint8))
        good = stats[:, cv.CC_STAT_AREA] > 80
        good[0] = False
        mask = good[labels]
        if mask.sum() < 900:
            reject[k] = "Tiny mask"
            continue
        if not cv.imwrite(
            str(folder / (k + "_Instrument.png")), mask.astype(np.uint8) * 255
        ):
            raise IOError(k)
        im = image(folder / (k + ".png"))
        neutral = (
            mask & (im.min(2) > 80) & (im.max(2) < 244) & (np.ptp(im, axis=2) < 28)
        )
        if k not in test and neutral.sum() > 500:
            gains[k] = np.median(im[neutral], 0)
        output.append(
            dict(name=k, mixed=True, T=np.linalg.inv(X).tolist(), **quality[k])
        )
    if gains:
        reference = np.median(list(gains.values()), 0)
        for v in output:
            k = v["name"]
            if k not in gains:
                continue
            gain = np.clip(reference / gains[k], 0.88, 1.12)
            v["bgr_gain"] = gain.tolist()
            path = folder / (k + ".png")
            cv.imwrite(str(path), np.clip(image(path) * gain, 0, 255).astype(np.uint8))
    c["refine"] = False
    c["objects"] = [dict(id="Instrument", bounds=box.tolist(), min_support=2)]
    save(
        folder / "views.json",
        dict(
            views=output,
            rejected=reject,
            holdout=sorted(holds),
            method="tabletop_rgbd",
            bounds_m=box.tolist(),
            manual_fields=fields,
            calibration=c.get("tag_map_source", "user"),
            validation="Internal consistency only. Tabletop masks use spatial bounds.",
        ),
    )
    return output


def enabled(root, c, cfg):
    fields = manual(root)
    return (
        cfg["source"] == "scan"
        and not c.get("objects")
        and len(c.get("tags", {})) >= 2
        and all(
            fields.get(k, {}).get("unit") == "mm"
            for k in ("overall_width", "overall_depth")
        )
    )


def report(scene, folder, c, cfg):
    cfg["local_rgbd"] = True
    info = read(folder / "views.json")
    save(scene / "registration.json", info)
    report = read(scene / "report.json")
    fields = info["manual_fields"]
    item = report["instruments"]["Instrument"]
    ext = np.array(item["extents_m"]) * 1000
    issues = ["tabletop_mask_estimated", "independent_metrology_missing"]
    if c.get("tag_map_source"):
        issues.append("estimated_tag_map")
    if "hole_effective_axial_depth" in fields:
        issues.append("hole_depth_not_verified")
    delta = []
    for i, key in enumerate(["overall_width", "overall_depth"]):
        fields[key]["mesh_extent_mm"] = float(ext[i])
        d = float(ext[i] - fields[key]["value"])
        fields[key]["extent_minus_prior_mm"] = d
        delta.append(d)
    cfg["dimension_errors_mm"] = delta
    report["mixed_issues"] = issues
    report["reference_dimensions"] = fields
    report["registration_summary"] = dict(
        fused=item["fused_views"],
        holdout=info["holdout"],
        reference_only=info["rejected"],
    )
    report["limitations"] = (
        "Width and depth bound the search volume. Height, interior and holes are not forced to nominal sizes. Occluded surfaces may be absent."
    )
    save(scene / "report.json", report)


def table_transform(poses, clouds, box):
    all_pts = []
    for k, X in poses.items():
        p = tr(clouds[k][0], X)
        use = (
            (np.abs(p[:, 2]) < 0.038)
            & ((p[:, 0] < box[0, 0]) | (p[:, 0] > box[1, 0]))
            & (np.abs(p[:, 0]) < 0.42)
            & (np.abs(p[:, 1]) < 0.42)
        )
        if use.sum() > 100:
            all_pts.append(p[use][:: max(1, use.sum() // 500)])
    T = np.eye(4)
    if not all_pts:
        return T
    p = np.vstack(all_pts)
    A = np.c_[p[:, :2], np.ones(len(p))]
    valid = np.ones(len(p), bool)
    for gate in [0.012, 0.006, 0.004, 0.004]:
        if valid.sum() < 100:
            return T
        v = np.linalg.lstsq(A[valid], p[valid, 2], rcond=None)[0]
        valid = np.abs(A @ v - p[:, 2]) < gate
    if np.linalg.norm(v[:2]) > 0.08 or abs(v[2]) > 0.03:
        return T
    T[:3, :3] = Rotation.from_rotvec([-v[1], v[0], 0]).as_matrix()
    T[2, 3] = -v[2] * T[2, 2]
    return T


def display(root, scene, c, views, folder):
    """Supplementary full-data model. It never replaces the independent QA scene."""
    from build import build
    from verify import check
    from copy import deepcopy

    # Always preserve the observation-based display; a photo-fit is a separate candidate.
    config = deepcopy(c)
    config["holdout"] = []
    config["objects"][0]["min_support"] = 1
    config["objects"][0]["display_cleanup"] = True
    K = np.array(c["K"])
    w, h = c["resolution"]
    dirs = (
        np.dstack(list(np.meshgrid(np.arange(w), np.arange(h))) + [np.ones((h, w))])
        @ np.linalg.inv(K).T
    )
    clouds = {}
    poses = {}
    quality = {}
    records = deepcopy(views)
    for v in records:
        k = v["name"]
        z = np.load(folder / (k + "_z.npy"), allow_pickle=False)
        clouds[k] = cloud(dirs * z[:, :, None], z)
        poses[k] = np.linalg.inv(v["T"])
        quality[k] = v
    box = np.array(c["objects"][0]["bounds"])
    poses = optimize(poses, clouds, quality, box)
    for v in records:
        v["T"] = np.linalg.inv(poses[v["name"]]).tolist()
    out = scene / "display"
    build(root, out, config, records, folder, display_only=True)
    add_inset(out, manual(root))
    save(out / "offline.json", check(out))
    save(out / "poses.json", dict(views=records, holdout=[], display_only=True))
    (scene / "说明.txt").write_text(
        "展示版请打开 display/lab.usda。展示版使用全部已配准画面，可能包含小孔补面和表面平滑，未独立验收。根目录 lab.usda 排除了检查视角，report.json 与 qa 仅对应根目录版本。",
        encoding="utf8",
    )


def add_inset(out, fields):
    """A removable visual liner for the box-shaped lower enclosure only."""
    import stage
    import trimesh
    from pxr import Usd, UsdGeom

    # Do not extrapolate this profile to unrelated instruments.
    if not {"rotor_hole_count", "overall_height", "overall_width"} <= fields.keys():
        return
    height = fields["overall_height"]["value"] / 1000
    width = fields["overall_width"]["value"] / 1000
    if not (0.25 < height < 0.31 and 0.28 < width < 0.34):
        return
    s = Usd.Stage.Open(str(out / "lab.usda"))
    g = UsdGeom.Mesh.Get(s, "/World/Instrument/Visual")
    points = np.asarray(g.GetPointsAttr().Get())
    a = np.asarray(g.ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
    p = tr(points, a)
    rows = []
    for z in np.linspace(0.036, 0.84 * height, 22):
        slab = p[np.abs(p[:, 2] - z) < 0.007]
        if len(slab) < 150:
            continue
        left, right = np.percentile(slab[:, 0], [3, 97])
        mid = slab[np.abs(slab[:, 0] - (left + right) / 2) < width * 0.41]
        if len(mid) < 50 or not 0.88 * width < right - left < 1.16 * width:
            continue
        front, rear = np.percentile(mid[:, 1], [2, 98])
        if rear - front < 0.42:
            continue
        rows.append((left, right, front, rear, z))
    if len(rows) < 16:
        return
    left, right, _, rear, _ = np.median(rows, axis=0)
    left += 0.020
    right -= 0.020
    rear = min(rear - 0.020, float(np.median(rows, axis=0)[2]) + 0.235)
    # Follow the slanted front from measured cross-sections. Never cap the top.
    vertices, faces = [], []
    for i, (_, _, front, _, z) in enumerate(rows):
        y = front + 0.032
        vertices.extend(
            [(left, rear, z), (left, y, z), (right, y, z), (right, rear, z)]
        )
        if not i:
            continue
        for j in range(3):
            k = 4 * (i - 1) + j
            faces.extend([(k, k + 1, k + 5), (k, k + 5, k + 4)])
    m = trimesh.Trimesh(vertices, faces, process=False)
    path = "/World/EstimatedLiner"
    UsdGeom.Xform.Define(s, path)
    mesh = stage.surface(s, path + "/Visual", m, None, "")
    mesh.GetDisplayColorAttr().Set([(0.37, 0.39, 0.40)])
    s.GetRootLayer().Save()
    report = read(out / "report.json")
    report["visual_liner"] = {
        "prim": path,
        "collision": False,
        "source": "Estimated from lower shell sections. Hide for inspection.",
    }
    save(out / "report.json", report)
