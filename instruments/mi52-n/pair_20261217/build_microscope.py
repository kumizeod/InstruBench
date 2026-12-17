from pathlib import Path
import os
from pxr import Usd, UsdGeom as G, UsdPhysics as P, UsdLux, PhysxSchema as X, Gf

os.chdir(Path(__file__).resolve().parent)
for n, file in enumerate(
    ["model2/photo_fit/lab.usda"], 2
):
    s = Usd.Stage.CreateNew(str(Path(f"test{n}.usda").resolve()))
    s.SetDefaultPrim(G.Xform.Define(s, "/World").GetPrim())
    G.SetStageMetersPerUnit(s, 1)
    G.SetStageUpAxis(s, "Z")
    scene = P.Scene.Define(s, "/World/physicsScene")
    scene.CreateGravityDirectionAttr((0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    api = X.PhysxSceneAPI.Apply(scene.GetPrim())
    api.CreateTimeStepsPerSecondAttr(240)
    api.CreateEnableGPUDynamicsAttr(False)
    api.CreateBroadphaseTypeAttr("MBP")
    obj = G.Xform.Define(s, "/World/Device").GetPrim()
    obj.GetReferences().AddReference("./" + file)
    if n == 1:
        UsdLux.DomeLight.Define(s, "/World/Fill").CreateIntensityAttr(600)
        sun = UsdLux.DistantLight.Define(s, "/World/Key")
        sun.CreateIntensityAttr(850)
        sun.AddRotateXYZOp().Set((35, -30, 0))
    else:
        for p in s.Traverse():
            if p.IsA(G.Mesh):
                P.CollisionAPI.Apply(p)
                P.MeshCollisionAPI.Apply(p).CreateApproximationAttr("none")
                X.PhysxCollisionAPI.Apply(p).CreateContactOffsetAttr(0.0005)
    table = G.Cube.Define(s, "/World/Table")
    table.CreateSizeAttr(1)
    table.AddTranslateOp().Set((0, 0, -0.02))
    table.AddScaleOp().Set((1.1, 1.1, 0.04))
    table.CreateDisplayColorAttr([(0.26, 0.32, 0.38)])
    P.CollisionAPI.Apply(table.GetPrim())
    cam = G.Camera.Define(s, "/World/Overview")
    eye, center = (
        ((0.46, -0.75, 0.49), (0, 0.015, 0.17))
        if n == 1
        else ((0.65, -1.02, 0.64), (0, -0.053, 0.27))
    )
    cam.AddTransformOp().Set(
        Gf.Matrix4d()
        .SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*center), Gf.Vec3d(0, 0, 1))
        .GetInverse()
    )
    cam.CreateFocalLengthAttr(31)
    cam.CreateClippingRangeAttr((0.01, 100))
    print(
        n,
        sum(p.HasAPI(P.CollisionAPI) for p in Usd.PrimRange(obj)),
        sum(p.IsA(G.Mesh) for p in Usd.PrimRange(obj)),
    )
    s.GetRootLayer().Save()
