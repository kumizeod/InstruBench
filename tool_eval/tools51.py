"""Independent tool geometry in the shared handle frame."""

import math
from pathlib import Path
from pxr import Usd, UsdGeom as G, UsdPhysics as P


def populate(s, tp, c, design, box):
    specs = c["tools"][design]
    mass = P.MassAPI.Apply(tp)
    mass.CreateMassAttr(specs["mass"])
    mass.CreateCenterOfMassAttr(tuple(specs["com"]))
    mass.CreateDiagonalInertiaAttr(tuple(specs["inertia"]))
    if "cell" in c and "asset" not in specs:
        box("Tool/Handle", c["tool_handle"], (0, 0, 0))
        d = c["tip"]
        box(
            "Tool/Stem",
            specs.get("shaft", [0.006, 0.0035, d - 0.018]),
            (0, 0, -(d + 0.018) / 2),
        )
        return
    if "asset" in specs:
        path = (Path(__file__).resolve().parents[1] / specs["asset"]).resolve(
            strict=True
        )
        part = G.Xform.Define(s, "/World/Tool/Model").GetPrim()
        part.GetReferences().AddReference(str(path))
        prims = list(Usd.PrimRange(part))
        if any(p.HasAPI(P.RigidBodyAPI) or p.IsA(P.Joint) for p in prims) or not any(
            p.HasAPI(P.CollisionAPI) for p in prims
        ):
            raise ValueError(
                "expected passive collision geometry without bodies/joints"
            )
        return
    sx, sy, sz = c["tool_handle"]
    box("Tool/Handle", (sx, sy, sz), (0, 0, 0))
    depth = c["fork_depth"]
    width = specs["gap"] / 2 + c["tine_width"]
    off = c["shaft_offset"]
    box("Tool/Neck", (0.009, 0.008, 0.023), (0, 0, -sz / 2 - 0.0115))
    box("Tool/Arm", (off + 0.006, 0.008, 0.008), (off / 2, 0, -0.041))
    box("Tool/Shaft", (0.005, 0.009, depth - 0.047), (off, 0, -(depth + 0.043) / 2))
    box("Tool/Bridge", (0.004, 2 * width, 0.003), (off, 0, -depth + 0.001), True)
    for i, sign in enumerate([-1, 1]):
        tine = G.Capsule.Define(s, "/World/Tool/Tine" + str(i))
        tine.CreateRadiusAttr(c["tine_radius"])
        tine.CreateAxisAttr("X")
        tine.CreateHeightAttr(c["tine_length"])
        tine.AddTranslateOp().Set(
            (
                off + c["tine_length"] * 0.5 * math.sqrt(0.75),
                sign * (specs["gap"] / 2 + c["tine_radius"]),
                -depth - c["tine_length"] * 0.25,
            )
        )
        tine.AddRotateYOp().Set(30)
        P.CollisionAPI.Apply(tine.GetPrim())
    # Passive roof above cap, leaving an open radial entry for the tube flange.
    roof = c["keeper_offset"]
    box(
        "Tool/Roof",
        (0.022, 0.015, 0.0015),
        (
            off + 0.011 * math.sqrt(0.75) + roof * 0.5,
            0,
            -depth - 0.0055 + roof * math.sqrt(0.75),
        ),
        True,
    )
