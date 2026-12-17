from pxr import Usd, UsdPhysics as P, PhysxSchema as X, UsdGeom as G, Sdf, Gf
import os, math
from pathlib import Path
import numpy as np

os.chdir(Path(__file__).resolve().parent)
src = Usd.Stage.Open("../pair_20261217/test2.usda")
layer = src.Flatten(False)
s = Usd.Stage.CreateNew(str(Path("MI52-N-XY.usdc").resolve()))
out = s.GetRootLayer()
Sdf.CopySpec(layer, "/World", out, "/World")
s.SetDefaultPrim(s.GetPrimAtPath("/World"))
G.SetStageMetersPerUnit(s, 1)
G.SetStageUpAxis(s, "Z")
root = "/World/XY"
art = G.Xform.Define(s, root).GetPrim()
P.ArticulationRootAPI.Apply(art)
api = X.PhysxArticulationAPI.Apply(art)
api.CreateEnabledSelfCollisionsAttr(False)
api.CreateSolverPositionIterationCountAttr(32)
api.CreateSolverVelocityIterationCountAttr(4)
dark = (0.018, 0.021, 0.025)


def body(name, pos, mass):
    p = G.Xform.Define(s, root + "/" + name)
    p.AddTranslateOp().Set(pos)
    p.AddOrientOp().Set(Gf.Quatf(1))
    P.RigidBodyAPI.Apply(p.GetPrim())
    P.MassAPI.Apply(p.GetPrim()).CreateMassAttr(mass)
    return str(p.GetPath())


def collision(p, approx=None):
    P.CollisionAPI.Apply(p)
    X.PhysxCollisionAPI.Apply(p).CreateContactOffsetAttr(0.00015)
    if approx:
        P.MeshCollisionAPI.Apply(p).CreateApproximationAttr(approx)
        if approx == "sdf":
            X.PhysxSDFMeshCollisionAPI.Apply(p).CreateSdfResolutionAttr(192)


def cylinder(path, r, h, z, col=dark, solid=True):
    c = G.Cylinder.Define(s, path)
    c.CreateRadiusAttr(r)
    c.CreateHeightAttr(h)
    c.AddTranslateOp().Set((0, 0, z))
    c.CreateDisplayColorAttr([col])
    if solid:
        collision(c.GetPrim())


def joint(typ, name, a, b, axis=None, limit=None, pos=(0, 0, 0)):
    j = typ.Define(s, root + "/Joints/" + name)
    if a:
        j.CreateBody0Rel().SetTargets([a])
    j.CreateBody1Rel().SetTargets([b])
    j.CreateLocalPos0Attr(pos)
    j.CreateLocalPos1Attr((0, 0, 0))
    if axis:
        j.CreateAxisAttr(axis)
        j.CreateLowerLimitAttr(-limit)
        j.CreateUpperLimitAttr(limit)
    return j


zero = (0, 0, 0)
base = body("Mount", zero, 0.25)
mass = P.MassAPI(s.GetPrimAtPath(base))
mass.CreateDiagonalInertiaAttr((0.001, 0.001, 0.001))
mass.CreateCenterOfMassAttr(zero)
joint(P.FixedJoint, "FixedBase", None, base)
rail = body("YRail", zero, 0.28)
tray = body("XCarrier", zero, 0.16)
for name, parent in [
    ("Carrier", tray),
    ("CarrierStops", tray),
    ("SlideRail", rail),
    ("SlideTop", rail),
]:
    old = "/World/Device/" + name
    new = parent + "/" + name
    Sdf.CopySpec(layer, old, out, new)
    s.RemovePrim(old)
    m = G.Mesh(s.GetPrimAtPath(new + "/Visual"))
    pts = np.array(m.GetPointsAttr().Get())
    if name == "SlideRail":
        pts[:, 2] = 0.293 + (pts[:, 2] - 0.2845) * (0.0125 / 0.021)
    elif parent == tray:
        pts[:, 2] += 0.0006
    m.GetPointsAttr().Set(pts)
    m.CreateExtentAttr([Gf.Vec3f(*pts.min(0).tolist()), Gf.Vec3f(*pts.max(0).tolist())])
    collision(m.GetPrim(), "sdf" if parent == tray else "convexHull")
s.RemovePrim("/World/Device/XYControl")
shaft = G.Xform.Define(s, rail + "/Spindle")
shaft.AddTranslateOp().Set((0.129, 0.025, 0))
cylinder(str(shaft.GetPath()) + "/Stem", 0.0078, 0.159, 0.2135)
cylinder(str(shaft.GetPath()) + "/Shoulder", 0.0105, 0.012, 0.287)
cylinder(str(shaft.GetPath()) + "/Spacer", 0.007, 0.006, 0.103, (0.046, 0.052, 0.059))
for name, z, r, h, axis, travel, a, b in [
    ("LowerX", 0.087, 0.013, 0.026, "X", 0.025, rail, tray),
    ("UpperY", 0.120, 0.015, 0.028, "Y", 0.020, base, rail),
]:
    pivot = (0.129, 0.025, z)
    knob = body(name, pivot, 0.038)
    cylinder(knob + "/Grip", r, h, 0)
    # Tactile ribs, with a light index line on the operator side.
    for i in range(48):
        bar = G.Cube.Define(s, knob + "/Rib%02d" % i)
        bar.CreateSizeAttr(1)
        angle = i * math.pi / 24
        bar.AddTranslateOp().Set((r * math.sin(angle), -r * math.cos(angle), 0))
        bar.AddRotateZOp().Set(i * 7.5)
        bar.AddScaleOp().Set((0.001 if i else 0.00145, 0.0008, h - 0.003))
        bar.CreateDisplayColorAttr([(0.032, 0.038, 0.045) if i else (0.68, 0.73, 0.76)])
    cylinder(knob + "/Cap", r - 0.001, 0.0006, h / 2, (0.034, 0.039, 0.045), False)
    j = joint(P.RevoluteJoint, name + "Turn", rail, knob, "Z", 150, pivot)
    drive = P.DriveAPI.Apply(j.GetPrim(), "angular")
    drive.CreateStiffnessAttr(0.018)
    drive.CreateDampingAttr(0.00065)
    drive.CreateMaxForceAttr(0.12)
    drive.CreateTargetPositionAttr(0)
    slide = joint(P.PrismaticJoint, "Slide" + axis, a, b, axis, travel)
    follow = X.PhysxMimicJointAPI.Apply(slide.GetPrim(), "rotX")
    follow.CreateReferenceJointRel().SetTargets([j.GetPath()])
    follow.CreateReferenceJointAxisAttr("rotX")
    follow.CreateGearingAttr(-travel / 150)
    follow.CreateOffsetAttr(0.0)
cam = G.Camera.Define(s, "/World/Controls")
cam.AddTransformOp().Set(
    Gf.Matrix4d()
    .SetLookAt(
        Gf.Vec3d(0.61, -0.24, 0.47), Gf.Vec3d(0.031, -0.022, 0.169), Gf.Vec3d(0, 0, 1)
    )
    .GetInverse()
)
cam.CreateFocalLengthAttr(29)
cam.CreateClippingRangeAttr((0.005, 10))
out.Save()
