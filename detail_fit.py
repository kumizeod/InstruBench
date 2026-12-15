"""Photographic landmarks for the supplied CT-G165R session. No image synthesis."""

import cv2 as cv
import numpy as np
from pxr import Usd, UsdGeom as G
from scipy.optimize import least_squares
from review import load

# Twelve manually identified image centres, counterclockwise from right.
landmarks = {
    36: [
        [446, 231],
        [434, 189],
        [405, 155],
        [363, 142],
        [319, 154],
        [288, 186],
        [272, 231],
        [286, 274],
        [318, 308],
        [361, 320],
        [405, 307],
        [435, 273],
    ],
    29: [
        [490, 253],
        [460, 213],
        [418, 196],
        [373, 196],
        [333, 212],
        [310, 248],
        [308, 290],
        [326, 334],
        [370, 360],
        [426, 364],
        [470, 339],
        [493, 299],
    ],
    32: [
        [368, 288],
        [362, 250],
        [340, 221],
        [304, 210],
        [267, 216],
        [237, 239],
        [218, 273],
        [218, 310],
        [242, 341],
        [276, 357],
        [316, 356],
        [351, 326],
    ],
}
roi = [
    (400, 280, 134),
    (499, 396, 126),
    (335, 190, 103),
    (287, 281, 113),
    (242, 252, 126),
    (214, 233, 126),
    (412, 124, 100),
    (365, 231, 129),
    (279, 264, 107),
    (416, 323, 140),
]


def fit(root):
    src = root / "scene"
    # Prefer the original scan for all fits, never use an earlier presentation mesh.
    s = Usd.Stage.Open(str(src / "lab.usda"))
    g = G.Mesh.Get(s, "/World/Instrument/Visual")
    x = np.array(g.GetPointsAttr().Get())
    A = np.asarray(g.ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
    p = (x @ A[:3, :3].T + A[:3, 3]) * 1000
    bands = []
    for z in range(310, 535, 10):
        a = p[(abs(p[:, 2] - z) < 6) & (abs(p[:, 0]) < 136)]
        if len(a) > 24:
            bands.append([z - 250, np.percentile(a[:, 1], 90)])
    if len(bands) < 10:
        raise ValueError("Lid fit too sparse")
    z, y = np.array(bands).T
    slope, base = least_squares(
        lambda a: a[0] * z + a[1] - y, [-0.48, 77], loss="soft_l1"
    ).x
    if not -0.65 < slope < -0.30:
        raise ValueError("Lid angle inconsistent with photos")
    lip = p[
        (p[:, 2] > 252)
        & (p[:, 2] < 262)
        & (np.abs(p[:, 0]) < 118)
        & (p[:, 1] < 12)
        & (p[:, 1] > -222)
    ]
    cx, cy, r = least_squares(
        lambda a: np.linalg.norm(lip[:, :2] - a[:2], axis=1) - a[2],
        [0, -102, 99],
        loss="soft_l1",
        f_scale=3,
    ).x
    if not (-130 < cy < -75 and 80 < r < 119):
        raise ValueError("Chamber fit outside scan")
    radial = np.linalg.norm(p[:, :2] - [cx, cy], axis=1)
    rotor = p[(radial > 48) & (radial < 61) & (p[:, 2] > 180) & (p[:, 2] < 231)]
    crown = float(np.percentile(rotor[:, 2], 95))
    angles = np.arange(12) * np.pi / 6
    unit = np.column_stack((np.cos(angles), np.sin(angles)))
    check = {}
    for key, pts in landmarks.items():
        H, _ = cv.findHomography(unit, np.array(pts, dtype=float))
        estimated = cv.perspectiveTransform(unit[:, None], H)[:, 0, :]
        check[str(key)] = float(
            np.sqrt(np.mean(np.sum((estimated - pts) ** 2, axis=1)))
        )
    if check["36"] > 4:
        raise ValueError("Poor macro alignment")
    # Scale is a photo prior, not verified metrology. Outer rim measured on the three views.
    ratios = []
    for k, diam in [(36, 270), (29, 301), (32, 242)]:
        sides = cv.fitEllipse(np.float32(landmarks[k]))[1]
        ratios.append(max(sides) / diam)
    pitch = float(np.median(ratios) * 60)
    face, _ = cv.findHomography(pitch * unit, np.float64(landmarks[36]))
    summary = load(src / "registration.json")
    accepted = {v["name"] for v in summary["views"]}
    records = {}
    for i, (u, v, radius) in enumerate(roi, 29):
        k = f"view{i:03d}"
        z = np.load(root / "raw" / (k + "_z.npy"), allow_pickle=False)
        y, x = np.indices(z.shape)
        mask = (x - u) ** 2 + (y - v) ** 2 < radius**2
        gray = cv.imread(str(root / "raw" / (k + ".png")), 0)
        records[k] = dict(
            in_global_fit=k in accepted,
            positive_depth_fraction=float(np.mean(z[mask] > 0)),
            laplacian_variance=float(cv.Laplacian(gray, cv.CV_32F)[mask].var()),
            local_use={
                36: "numbered dial and hole positions",
                29: "hub top and spacing",
                32: "spacing cross-check",
            }.get(i, "reference"),
        )
    return dict(
        lid_slope=float(slope),
        hinge_y_mm=float(base - 32),
        axis_y_mm=float(cy),
        rim_z_mm=crown,
        pitch_mm=pitch,
        mouth_mm=7.6,
        face_to_photo=face.tolist(),
        landmark_rms_pixels=check,
        detail_sources=records,
        limits="All estimates for visualization. Depth of individual holes is not validated.",
    )
