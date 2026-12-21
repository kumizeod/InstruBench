"""Independent tool geometry in the shared handle frame."""

from pathlib import Path
from pxr import Usd, UsdGeom as G, UsdPhysics as P


def populate(s, tp, c, design, box):
    specs = c["tools"][design]
    mass = P.MassAPI.Apply(tp)
    mass.CreateMassAttr(specs["mass"])
    mass.CreateCenterOfMassAttr(tuple(specs["com"]))
    mass.CreateDiagonalInertiaAttr(tuple(specs["inertia"]))
    if "asset" not in specs:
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
