"""Offline USD integrity checks and separate synthetic silhouette benchmark."""

from capture import *
from pxr import Usd, UsdGeom as G, UsdPhysics as P, UsdUtils
import sys, tempfile
from geometry import evaluate
import trimesh as tm


def check(root):
    s = Usd.Stage.Open(str(root / "lab.usda"))
    layers, assets, missing = UsdUtils.ComputeAllDependencies(str(root / "lab.usda"))
    if missing:
        raise ValueError(str(missing))
    assert (
        s.GetDefaultPrim()
        and G.GetStageUpAxis(s) == "Z"
        and G.GetStageMetersPerUnit(s) == 1
    )
    job = read(root / "job.json")
    for camera in job["cameras"]:
        assert s.GetPrimAtPath("/World/" + camera).IsA(G.Camera)
    for p in s.Traverse():
        if p.IsA(G.Mesh):
            g = G.Mesh(p)
            st = G.PrimvarsAPI(p).GetPrimvar("st")
            if st and st.GetInterpolation() == "faceVarying":
                assert len(st.ComputeFlattened()) == len(
                    g.GetFaceVertexIndicesAttr().Get()
                )
    dofs = [
        p.GetName()
        for p in s.Traverse()
        if p.IsA(P.RevoluteJoint) or p.IsA(P.PrismaticJoint)
    ]
    roots = [str(p.GetPath()) for p in s.Traverse() if p.HasAPI(P.ArticulationRootAPI)]
    result = dict(
        cameras=len(job["cameras"]),
        layers=len(layers),
        missing=[],
        articulations=roots,
        joints=dofs,
    )
    if job["robot"] and job["robot"]["asset"].endswith(".usdz"):
        assert len(roots) == 1, "Check articulation root"
        if job["robot"].get("trajectory"):
            keys = (
                (root / job["robot"]["trajectory"])
                .read_text(encoding="utf-8-sig")
                .splitlines()[0]
                .split(",")[1:]
            )
            if set(keys) - set(dofs):
                raise ValueError("Unknown joints: " + str(set(keys) - set(dofs)))
    return result


def benchmark(root):
    s = Usd.Stage.Open(str(root / "lab.usda"))
    g = G.Mesh.Get(s, "/World/Meter/Visual")
    mesh = tm.Trimesh(
        np.array(g.GetPointsAttr().Get()),
        np.array(g.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3),
        process=False,
    )
    mesh.apply_transform(
        np.array(g.ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
    )
    src = Path(__file__).resolve().parent / "fixture"
    c = read(src / "cell.json")
    registered = src / "registered"
    v = next(
        v for v in read(registered / "views.json")["views"] if v["name"] == "view007"
    )
    mask = (image(src / "truth/view007_Meter.png")[:, :, 0] > 127).astype(np.uint8)
    result = evaluate(
        mesh,
        [(v, mask)],
        np.array(c["K"]),
        registered,
        root / "qa",
        "truth",
        ["view007"],
    )
    result["synthetic"] = True
    result["size_and_position_prior_used"] = True
    result["robot_visible_in_inputs"] = False
    result["size_error_mm"] = ((mesh.extents - [0.396, 0.332, 0.278]) * 1000).tolist()
    assert result["view007"]["iou"] > 0.85
    return result


if __name__ == "__main__":
    root = Path(sys.argv[1]).resolve()
    report = check(root)
    if "--fixture" in sys.argv:
        report["benchmark"] = benchmark(root)
    save(root / "offline.json", report)
    print(report)
