"""Verify the default rigid fingertip exclusion using the actual USD collision hull.
Offline only, requires usd-core, scipy and numpy.
"""

import json
from pathlib import Path
import numpy as np
from scipy.spatial import ConvexHull
from pxr import Usd, UsdGeom


def audit():
    root = Path(__file__).resolve().parents[2]
    stage = Usd.Stage.Open(
        str(root / "robot/sr5_rg75/usd/xMateSR5_RG75/payloads/geometries.usd")
    )
    pad = UsdGeom.Mesh.Get(stage, "/Geometries/collision_2/collision_2")
    vertices = np.array(pad.GetPointsAttr().Get(), dtype=float)
    centre = (vertices.min(0) + vertices.max(0)) / 2
    eq = ConvexHull(vertices).equations
    radius = float(np.min(-(eq[:, :3] @ centre + eq[:, 3])))
    reach = float(np.max(np.linalg.norm(vertices - centre, axis=1)))
    if not (2 * radius > 0.009 and reach < 0.034):
        raise ValueError("finger may enter slot")
    return dict(
        slot_m=0.009,
        depth_m=0.034,
        inscribed_diameter_m=2 * radius,
        reach_from_centre_m=reach,
    )


if __name__ == "__main__":
    print(json.dumps(audit(), indent=2))
