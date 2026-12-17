"""Sample radial clearance in authored mesh rings along the screw trajectory."""

from pathlib import Path
import os, json
import numpy as np
from pxr import Usd

os.chdir(Path(__file__).resolve().parent)
s = Usd.Stage.Open("ThreadedFull.usda")


def rings(path, center):
    pts = (
        np.asarray(
            s.GetPrimAtPath(path).GetAttribute("points").Get(), dtype=float
        ).reshape(-1, 160, 3)
        * 1000
        - center
    )
    return np.linalg.norm(pts[:, :, :2], axis=2)


m = rings("/World/Instrument/CentralHub/MaleThread", [0, -93.43, 209])[5:181]
f = rings("/World/RotorLid/Links/cover/Visuals/FemaleThread", [0, 0, 0])[::-1][:176]
samples = []
for i in range(36):
    clearance = f[: 176 - i * 5] - np.roll(m[i * 5 :], -16 * i, axis=1)
    samples.append([i / 10, i * 0.2, float(clearance.min())])
assert (
    abs(f.min() * 2 - 28) < 0.001
    and abs(m.max() * 2 - 29) < 0.001
    and min(row[2] for row in samples) > 0.1999
)
Path("geometry.json").write_text(
    json.dumps(
        dict(
            bore_min_diameter_mm=2 * f.min(),
            male_max_diameter_mm=2 * m.max(),
            turns_lift_mm_min_radial_gap_mm=samples,
        ),
        indent=2,
    )
)
