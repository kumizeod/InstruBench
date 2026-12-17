"""Compose assets without editing either source. All construction dimensions below in mm."""

import os, math
from pathlib import Path
from pxr import Usd, UsdGeom as G, UsdPhysics as P, PhysxSchema as X, UsdShade, Gf, Sdf
import numpy as np

os.chdir(Path(__file__).resolve().parent)
cy = -93.43
zseat = 209.0
R = 13.65


def stage(name):
    return Usd.Stage.CreateNew(str(Path(name).resolve()))


s = stage("CT-G165R-5.1.usda")
s.SetDefaultPrim(G.Xform.Define(s, "/World").GetPrim())
G.SetStageMetersPerUnit(s, 1)
G.SetStageUpAxis(s, "Z")
scene = P.Scene.Define(s, "/World/physicsScene")
scene.CreateGravityDirectionAttr((0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
api = X.PhysxSceneAPI.Apply(scene.GetPrim())
api.CreateTimeStepsPerSecondAttr(480)
api.CreateEnableGPUDynamicsAttr(False)
api.CreateBroadphaseTypeAttr("MBP")


def ref(path, file):
    p = G.Xform.Define(s, path).GetPrim()
    p.GetReferences().AddReference("./" + file)
    return p


inst = ref("/World/Instrument", "CT-G165R/CT-G165R.usda")
base = "/World/Instrument/"
hub = base + "CentralHub"
s.GetPrimAtPath(hub + "/Visual").SetActive(False)


def coll(p, approx=None, offset=0.075):
    P.CollisionAPI.Apply(p)
    if approx:
        P.MeshCollisionAPI.Apply(p).CreateApproximationAttr(approx)
    a = X.PhysxCollisionAPI.Apply(p)
    a.CreateRestOffsetAttr(0)
    a.CreateContactOffsetAttr(offset * 0.001)


def mesh(path, points, faces):
    m = G.Mesh.Define(s, path)
    m.CreateSubdivisionSchemeAttr("none")
    m.CreatePointsAttr((np.array(points) * 0.001).astype("f"))
    m.CreateFaceVertexCountsAttr([len(f) for f in faces])
    m.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
    return m


def lathe(path, profile):
    n = 160
    v = []
    faces = []
    for r, z in profile:
        for i in range(n):
            t = math.tau * i / n
            v.append((r * math.cos(t), cy + r * math.sin(t), z))
    for j in range(len(profile)):
        for i in range(n):
            a = j * n + i
            b = j * n + (i + 1) % n
            c = (b + n) % len(v)
            d = (a + n) % len(v)
            faces.extend([[a, b, c], [a, c, d]])
    m = mesh(path, v, faces)
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(
        UsdShade.Material(s.GetPrimAtPath(hub + "/Material"))
    )
    # A convex shoulder and guide have the same exterior mating surface.
    for label, r, z0, z1 in [
        ("Shoulder", 17.45, 201, zseat),
        ("Guide", R, zseat, 220.83),
    ]:
        c = G.Cylinder.Define(s, hub + "/" + label)
        c.CreateRadiusAttr(r * 0.001)
        c.CreateHeightAttr((z1 - z0) * 0.001)
        c.AddTranslateOp().Set((0, cy * 0.001, (z0 + z1) * 0.0005))
        c.CreateVisibilityAttr("invisible")
        coll(c.GetPrim(), offset=0.04)


lathe(
    hub + "/Seat51",
    [
        (5, 199.83),
        (17.75, 199.83),
        (17.75, 204.83),
        (17.45, 205.5),
        (17.45, zseat),
        (R, zseat),
        (R, 219.8),
        (12.95, 220.83),
        (5, 220.83),
    ],
)
top = G.Mesh(s.GetPrimAtPath(base + "HubTop/Visual"))
pts = np.array(top.GetPointsAttr().Get())
pts[:, :2] = (pts[:, :2] - [0, cy / 1000]) * (12.95 / 14.85) + [0, cy / 1000]
top.GetPointsAttr().Set(pts)
rot = s.GetPrimAtPath(base + "Rotor/Visual")
coll(rot, "none", 0.08)
# Use exact static triangle bores, separate rigid sleeve proxies preserve the axial opening.
lid = ref("/World/RotorLid", "Lid/asset.usda")
lid.GetVariantSet("Physics").SetVariantSelection("physx")
cover = "/World/RotorLid/Links/cover"
body = s.GetPrimAtPath(cover)
G.Xformable(body).AddTranslateOp().Set((0, cy / 1000, (zseat + 0.08) / 1000))
G.Xformable(body).AddOrientOp().Set(Gf.Quatf(1))
X.PhysxContactReportAPI.Apply(body).CreateThresholdAttr(0)
rig = X.PhysxRigidBodyAPI.Apply(body)
rig.CreateSolverPositionIterationCountAttr(32)
rig.CreateSolverVelocityIterationCountAttr(4)
rig.CreateAngularDampingAttr(0.25)
for p in list(Usd.PrimRange(body)):
    if p.HasAPI(P.CollisionAPI):
        if "blue_lower_collar" in str(p.GetPath()):
            p.SetActive(False)
        else:
            coll(p, offset=0.08)
# Approximate thread crests with a continuous minimum ID. Keep source visuals.
for i in range(32):
    v = []
    for z in (0.0, 17.65):
        for radius, angle in [(14.0, i), (17.5, i), (17.5, i + 1), (14.0, i + 1)]:
            a = angle * math.tau / 32
            r = radius / (math.cos(math.pi / 32) if radius < 15 else 1)
            v.append((r * math.cos(a), r * math.sin(a), z))
    m = mesh(
        cover + f"/SleeveProxy/Part{i:02}",
        v,
        [
            [3, 2, 1, 0],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ],
    )
    m.CreateVisibilityAttr("invisible")
    coll(m.GetPrim(), "convexHull", 0.045)


# Single dynamic measured tube, with full slot orientation baked into its world transform.
def add_tube(i):
    p = ref("/World/Tube%02d" % i, "CT-G165R/Tube_5ml.usda")
    slot = s.GetPrimAtPath(base + "Rotor/Slots/S%02d" % i)
    mat = G.Xformable(slot).ComputeLocalToWorldTransform(0)
    x = G.Xformable(p)
    x.AddTranslateOp().Set(mat.Transform(Gf.Vec3d(0, 0, 0.00005)))
    x.AddOrientOp().Set(Gf.Quatf(mat.ExtractRotationQuat()))
    v = s.GetPrimAtPath(str(p.GetPath()) + "/Visual")
    P.CollisionAPI(v).CreateCollisionEnabledAttr(False)
    s.GetPrimAtPath(str(p.GetPath()) + "/Material/PBR").GetAttribute(
        "inputs:opacity"
    ).Set(1.0)
    for label, r, z0, z1 in [
        ("Bottom", 6.25, -43.75, -43.75),
        ("Barrel", 6.25, -43.75, 3.7),
        ("Cap", 7.15, 3.7, 5.0),
    ]:
        g = (G.Sphere if z0 == z1 else G.Cylinder).Define(
            s, str(p.GetPath()) + "/" + label
        )
        g.CreateRadiusAttr(r * 0.001)
        if z1 != z0:
            g.CreateHeightAttr((z1 - z0) * 0.001)
        g.AddTranslateOp().Set((0, 0, (z0 + z1) * 0.0005))
        g.CreateVisibilityAttr("invisible")
        coll(g.GetPrim(), offset=0.035)
    X.PhysxRigidBodyAPI.Apply(p).CreateSolverPositionIterationCountAttr(20)


add_tube(1)
from pxr import UsdLux

fill = UsdLux.SphereLight.Define(s, "/World/Fill")
fill.CreateIntensityAttr(3500)
fill.CreateRadiusAttr(0.055)
fill.AddTranslateOp().Set((0.055, -0.18, 0.51))
for name, eye, target, focal in [
    ("Overview", (0.53, -0.86, 0.78), (0, -0.07, 0.255), 24),
    ("Seat", (0.185, -0.36, 0.52), (0, cy * 0.001, 0.221), 50),
    ("Detail", (0.18, -0.31, 0.382), (0, cy * 0.001, 0.235), 41),
]:
    c = G.Camera.Define(s, "/World/" + name)
    c.AddTransformOp().Set(
        Gf.Matrix4d()
        .SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
        .GetInverse()
    )
    c.CreateFocalLengthAttr(focal)
    c.CreateClippingRangeAttr((0.002, 10))
s.GetRootLayer().Save()
for name in ["FullRack", "NoLid", "Empty"]:
    s = stage(name + ".usda")
    s.GetRootLayer().subLayerPaths = ["./CT-G165R-5.1.usda"]
    s.SetDefaultPrim(s.GetPrimAtPath("/World"))
    G.SetStageMetersPerUnit(s, 1)
    G.SetStageUpAxis(s, "Z")
    if name == "FullRack":
        for i in range(2, 13):
            add_tube(i)
    if name == "NoLid":
        s.GetPrimAtPath("/World/RotorLid").SetActive(False)
    if name == "Empty":
        s.GetPrimAtPath("/World/Tube01").SetActive(False)
    s.GetRootLayer().Save()
