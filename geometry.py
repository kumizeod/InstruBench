from capture import *
from skimage.measure import marching_cubes
from scipy.ndimage import gaussian_filter, label
import trimesh as tm


def project(x, v, K):
    T = np.array(v["T"])
    p = x @ T[:3, :3].T + T[:3, 3]
    uv = p @ K.T
    return uv[:, :2] / np.maximum(uv[:, 2:], 1e-8), p[:, 2]


def masks(folder, views, obj, c):
    result = []
    for v in views:
        f = folder / (v["name"] + "_" + obj["id"] + ".png")
        if not f.exists():
            continue
        m = cv.imread(str(f), 0)
        if m is None or list(m.shape[1::-1]) != c["resolution"]:
            raise ValueError(str(f))
        if (m > 127).any():
            result.append((v, (m > 127).astype("uint8")))
    return result


def carve(o, c, data):
    if len(data) < 3:
        raise ValueError(f"{o['id']} needs >=3 masks plus any holdout")
    lo, hi = np.array(o["bounds"], float)
    step = float(c["voxel_m"])
    shape = np.ceil((hi - lo) / step).astype(int)
    pitch = (hi - lo) / shape
    if step <= 0 or min(shape) < 3 or np.prod(shape) > 25000000:
        raise ValueError("Check bounds and voxel_m")
    occ = np.zeros(shape, bool)
    K = np.array(c["K"])
    planes = [(v, cv.dilate(m, np.ones((3, 3), np.uint8))) for v, m in data]
    for i in range(0, occ.size, 200000):
        ind = np.arange(i, min(occ.size, i + 200000))
        xyz = lo + (np.array(np.unravel_index(ind, shape)).T + 0.5) * pitch
        votes = np.zeros(len(ind), int)
        for v, mask in planes:
            uv, z = project(xyz, v, K)
            u, y = np.rint(uv).astype(np.int64).T
            valid = (
                (z > 0)
                & (u >= 0)
                & (u < mask.shape[1])
                & (y >= 0)
                & (y < mask.shape[0])
            )
            votes[valid] += mask[y[valid], u[valid]]
        occ.flat[ind] = votes >= max(3, len(data) - int(o.get("outlier_views", 0)))
    regions, n = label(occ)
    if not n:
        raise ValueError("Empty visual hull. Check poses, masks and bounds")
    occ = regions == (1 + np.argmax(np.bincount(regions.ravel())[1:]))
    v, f, *_ = marching_cubes(
        gaussian_filter(np.pad(occ, 2).astype(np.float32), 0.85), 0.5
    )
    mesh = tm.Trimesh(lo + (v - 1.5) * pitch, f)
    if mesh.volume < 0:
        mesh.invert()
    return mesh


def atlas(mesh, train, K, folder, dest):
    h, w = train[0][1].shape
    cols = int(np.ceil(np.sqrt(len(train))))
    rows = (len(train) + cols - 1) // cols
    ratio = min(1, 8192 / max(w * cols, h * rows))
    tw, th = int(w * ratio), int(h * ratio)
    img = np.zeros((rows * th, cols * tw, 3), np.uint8)
    best = np.full(len(mesh.faces), -1e8)
    uv = np.zeros((len(best), 3, 2), np.float32)
    for j, (v, mask) in enumerate(train):
        x = j % cols
        y = j // cols
        tile = image(folder / (v["name"] + ".png"))
        img[y * th : (y + 1) * th, x * tw : (x + 1) * tw] = cv.resize(tile, (tw, th))
        coords, z = project(mesh.vertices, v, K)
        eye = np.linalg.inv(v["T"])[:3, 3]
        vec = eye - mesh.triangles_center
        score = np.sum(mesh.face_normals * vec, axis=1) / np.linalg.norm(vec, axis=1)
        center = coords[mesh.faces].mean(1).round().astype(int)
        inside = (
            (center[:, 0] >= 0)
            & (center[:, 0] < w)
            & (center[:, 1] >= 0)
            & (center[:, 1] < h)
        )
        dist = cv.distanceTransform(mask, cv.DIST_L2, 3)
        margin = dist[center[:, 1].clip(0, h - 1), center[:, 0].clip(0, w - 1)]
        if v.get("mixed"):
            # Prevent an occluding surface or the far side of the model from painting a face.
            dep = np.load(folder / (v["name"] + "_z.npy"), allow_pickle=False)
            target = dep[center[:, 1].clip(0, h - 1), center[:, 0].clip(0, w - 1)]
            optical = z[mesh.faces].mean(1)
            residual = np.abs(optical - target)
            good = inside & (margin >= 1) & (target > 0) & (residual < 0.012)
            score = np.abs(score) + 0.12 / np.maximum(optical, 0.15) - residual * 30
            score[~good] = -10.0
        else:
            score -= 2 * (~inside | (margin < 1))
        update = score > best
        best[update] = score[update]
        uv[update] = (np.clip(coords[mesh.faces[update]] / [w, h], 0, 1) + [x, y]) / [
            cols,
            rows,
        ]
    if train[0][0].get("mixed"):
        img[:10, :10] = 150
        uv[best <= 0] = [5 / img.shape[1], 5 / img.shape[0]]
    uv[:, :, 1] = 1 - uv[:, :, 1]
    cv.imwrite(str(dest), img)
    return uv.reshape(-1, 2), float(np.mean(best <= 0))


def evaluate(mesh, data, K, src, out, key, hold):
    result = {}
    for v, mask in data:
        if v.get("mixed") and v["name"] not in hold:
            continue
        coords, z = project(mesh.vertices, v, K)
        pix = np.rint(np.clip(coords, -100000, 100000)).astype(np.int32)
        pred = np.zeros_like(mask)
        for tri in pix[mesh.faces[(z[mesh.faces] > 0.01).all(1)]]:
            cv.fillConvexPoly(pred, tri, 1)
        iou = float((pred & mask).sum() / max(1, (pred | mask).sum()))
        im = image(src / (v["name"] + ".png"))
        for m, col in [(mask, (255, 185, 0)), (pred, (0, 148, 255))]:
            cv.drawContours(
                im,
                cv.findContours(m, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)[0],
                -1,
                col,
                2,
            )
        cv.imwrite(str(out / (key + "_" + v["name"] + ".jpg")), im)
        result[v["name"]] = dict(iou=iou, holdout=v["name"] in hold)
    return result
