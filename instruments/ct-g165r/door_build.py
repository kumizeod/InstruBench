from pathlib import Path
from pxr import Usd, UsdPhysics as P, UsdGeom as G, PhysxSchema as X, Gf, Sdf, UsdShade
import numpy as np, os

os.chdir(Path(__file__).resolve().parent)
s = Usd.Stage.CreateNew(str(Path("Final.usda").resolve()))
s.GetRootLayer().subLayerPaths = ["./Threaded.usda"]
s.SetDefaultPrim(s.GetPrimAtPath("/World"))
G.SetStageMetersPerUnit(s, 1)
G.SetStageUpAxis(s, "Z")
path = "/World/Door"
door = G.Xform.Define(s, path)
pivot = (0, 0.05004, 0.258)
door.AddTranslateOp().Set(pivot)
door.AddOrientOp().Set(Gf.Quatf(1))
p = door.GetPrim()
P.RigidBodyAPI.Apply(p)
X.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0)
r = X.PhysxRigidBodyAPI.Apply(p)
r.CreateDisableGravityAttr(True)
r.CreateSleepThresholdAttr(0.0)
mass = P.MassAPI.Apply(p)
mass.CreateMassAttr(1.15)
mass.CreateCenterOfMassAttr((0, -0.155, 0.01))
mass.CreateDiagonalInertiaAttr((0.0095, 0.009, 0.018))
base = "/World/Instrument/"
a = np.radians(64.475)
c = np.cos(a)
d = np.sin(a)
for (
    name
) in "Lid LidLiner UpperSeal SightGlassRim LidFasteners LockPins LiftEye".split():
    source = s.GetPrimAtPath(base + name + "/Visual")
    mesh = G.Mesh.Define(s, path + "/" + name)
    for attr in source.GetAttributes():
        if (
            attr.GetName()
            in [
                "points",
                "faceVertexIndices",
                "faceVertexCounts",
                "normals",
                "subdivisionScheme",
                "primvars:st",
                "primvars:st:indices",
                "doubleSided",
            ]
            and attr.HasAuthoredValue()
        ):
            dest = mesh.GetPrim().CreateAttribute(attr.GetName(), attr.GetTypeName())
            dest.Set(attr.Get())
            if attr.HasMetadata("interpolation"):
                dest.SetMetadata("interpolation", attr.GetMetadata("interpolation"))
    mat = UsdShade.MaterialBindingAPI(source).ComputeBoundMaterial()[0]
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    v = (np.array(mesh.GetPointsAttr().Get()) * 1000 - [0, 50.04, 249]) @ [
        [1, 0, 0],
        [0, c, d],
        [0, -d, c],
    ]
    if name in ("Lid", "LidLiner"):
        v[:, 1] *= 0.934
    elif name == "UpperSeal":
        v[:, 1] += 31.43
        v[:, 2] = -5.7 + (v[:, 2] + 17.56) * 0.32
    elif name == "LockPins":
        v[:, 1] += 22.86
        v[:, 2] = -15 + (v[:, 2] + 33.56) * 0.38
    elif name == "LiftEye":
        v[:, 2] += 1
    else:
        v[:, 1] += 31.43
        v[:, 2] += 4
    mesh.CreatePointsAttr((v / 1000).astype("f"))
    if mesh.GetNormalsAttr().HasAuthoredValue():
        mesh.GetNormalsAttr().Set(
            (
                np.array(mesh.GetNormalsAttr().Get())
                @ [[1, 0, 0], [0, c, d], [0, -d, c]]
            ).astype("f")
        )
    source.SetActive(False)
for name in ["LiftRod", "LiftSupport", "LiftLabel"]:
    s.GetPrimAtPath(base + name + "/Visual").SetActive(False)
# Thin, independently animated telescopic support.
for name, radius, material in [
    ("Barrel", 0.004, "LiftSupport"),
    ("Rod", 0.0025, "LiftRod"),
]:
    rod = G.Cylinder.Define(s, "/World/" + name)
    rod.CreateRadiusAttr(radius)
    rod.CreateHeightAttr(1.0)
    rod.AddTransformOp()
    UsdShade.MaterialBindingAPI.Apply(rod.GetPrim()).Bind(
        UsdShade.Material(s.GetPrimAtPath(base + material + "/Material"))
    )


def box(name, xyz, size):
    b = G.Cube.Define(s, path + "/" + name)
    b.CreateSizeAttr(1)
    b.AddTranslateOp().Set(xyz)
    b.AddScaleOp().Set(size)
    b.CreateVisibilityAttr("invisible")
    P.CollisionAPI.Apply(b.GetPrim())
    X.PhysxCollisionAPI.Apply(b.GetPrim()).CreateContactOffsetAttr(0.0001)


box("PanelCollision", (0, -0.166, 0.0135), (0.303, 0.293, 0.033))


def trim(name, pos, size, moving=True):
    root = path if moving else "/World"
    b = G.Cube.Define(s, root + "/" + name)
    b.CreateSizeAttr(1)
    b.AddTranslateOp().Set(pos)
    b.AddScaleOp().Set(size)
    UsdShade.MaterialBindingAPI.Apply(b.GetPrim()).Bind(
        UsdShade.Material(s.GetPrimAtPath(base + "Lid/Material"))
    )
    if moving:
        P.CollisionAPI.Apply(b.GetPrim())
        X.PhysxCollisionAPI.Apply(b.GetPrim()).CreateContactOffsetAttr(0.0001)


trim("FrontLip", (0, -0.310, -0.008), (0.299, 0.006, 0.016))
for n, sign in [("Left", -1), ("Right", 1)]:
    trim(n + "Lip", (sign * 0.147, -0.161, -0.008), (0.005, 0.292, 0.016))
trim("Bridge", (0, 0.072, 0.248), (0.304, 0.035, 0.016), False)
for i in [-1, 1]:
    box("Catch" + str(i + 1), (0.107 * i, -0.276, -0.009), (0.017, 0.016, 0.011))
j = P.RevoluteJoint.Define(s, "/World/Hinge")
j.CreateBody1Rel().SetTargets([path])
j.CreateLocalPos0Attr(pivot)
j.CreateLocalPos1Attr((0, 0, 0))
j.CreateAxisAttr("X")
j.CreateLowerLimitAttr(-64.475)
j.CreateUpperLimitAttr(0.0)
drive = P.DriveAPI.Apply(j.GetPrim(), "angular")
drive.CreateStiffnessAttr(2.0)
drive.CreateDampingAttr(0.075)
drive.CreateMaxForceAttr(15)
drive.CreateTargetPositionAttr(0)
for name, eye, target, focal in [
    ("Front", (0.21, -1.04, 0.69), (0, -0.11, 0.27), 24),
    ("Touch", (0, -0.59, 0.43), (0, -0.32, 0.21), 32),
    ("Side", (0.72, -0.82, 0.56), (0, -0.09, 0.27), 26),
]:
    cam = G.Camera.Define(s, "/World/" + name)
    cam.AddTransformOp().Set(
        Gf.Matrix4d()
        .SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
        .GetInverse()
    )
    cam.CreateFocalLengthAttr(focal)
    cam.CreateClippingRangeAttr((0.001, 10))
import sys

sys.path.insert(0, os.getcwd())
from mechanism import support

support(s, 0)
s.GetRootLayer().Save()
f = Usd.Stage.CreateNew(str(Path("FinalFull.usda").resolve()))
f.GetRootLayer().subLayerPaths = ["./Final.usda", "./ThreadedFull.usda"]
f.SetDefaultPrim(f.GetPrimAtPath("/World"))
G.SetStageMetersPerUnit(f, 1)
G.SetStageUpAxis(f, "Z")
f.GetRootLayer().Save()
