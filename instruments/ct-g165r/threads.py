"""Build a right-handed coaxial screw pair, lengths in mm except authored USD units."""

from pathlib import Path
import os, math, json
import numpy as np
from pxr import (
    Usd,
    UsdGeom as G,
    UsdPhysics as P,
    PhysxSchema as X,
    UsdShade as U,
    Gf,
    Sdf,
)

os.chdir(Path(__file__).resolve().parent)
pitch = 2.0
turns = 3.5
travel = pitch * turns
seat = 209.0
cy = -93.43
gap = 0.20
inst = "/World/Instrument/CentralHub"
assembly = "/World/RotorLid"
cover = assembly + "/Links/cover"
s = Usd.Stage.CreateNew(str(Path("Threaded.usda").resolve()))
s.GetRootLayer().subLayerPaths = ["./CT-G165R-5.1.usda"]
s.SetDefaultPrim(s.GetPrimAtPath("/World"))
G.SetStageMetersPerUnit(s, 1)
G.SetStageUpAxis(s, "Z")
s.GetPrimAtPath(inst + "/Seat51").SetActive(False)
s.GetPrimAtPath(cover + "/Visuals/blue_lower_collar").SetActive(False)
s.GetPrimAtPath(cover).GetAttribute("xformOp:translate").Set(
    (0, cy * 0.001, seat * 0.001)
)


def radius(z, angle):
    phase = (z / pitch - angle / (2 * np.pi)) % 1.0
    return 14 + 0.70 * np.clip((0.425 - np.abs(phase - 0.5)) / 0.325, 0, 1)


def profile(male):
    rows = []

    def add(r, z):
        rows.append((r, z))

    if male:
        for r, z in [
            (5, -9.17),
            (17.75, -9.17),
            (17.75, -4.17),
            (17.45, -3.5),
            (17.45, 0),
        ]:
            add(r, z)
    for z in np.linspace(0, travel, 1 + round(travel / 0.04)):
        r = radius(z, theta)
        if male:
            r = 13.65 + (r - gap - 13.65) * min(1, z / 0.34, (travel - z) / 0.34)
        else:
            r = 14.7 + (r - 14.7) * min(1, z / 0.36, (travel - z) / 0.36)
        add(r, z)
    if male:
        for r, z in [(13.65, 10.8), (12.95, 11.83), (5, 11.83)]:
            add(r, z)
    else:
        add(14.7, 17.65)
        add(17.8, 17.65)
        add(17.8, 0.3)
        add(17.5, 0)
        rows.reverse()
    return rows


N = 160
theta = np.arange(N) * math.tau / N
for male in [True, False]:
    name = inst + "/MaleThread" if male else cover + "/Visuals/FemaleThread"
    material = inst + "/Material" if male else assembly + "/Looks/cobalt"
    v = []
    faces = []
    rows = profile(male)
    for j, (r, z) in enumerate(rows):
        v.extend(np.column_stack([r * np.cos(theta), r * np.sin(theta), np.full(N, z)]))
        for i in range(N):
            a = j * N + i
            b = j * N + (i + 1) % N
            c = (b + N) % (N * len(rows))
            d = (a + N) % (N * len(rows))
            faces.extend([[a, b, c], [a, c, d]])
    m = G.Mesh.Define(s, name)
    m.CreateSubdivisionSchemeAttr("none")
    m.CreatePointsAttr(
        ((np.array(v) + ([0, cy, seat] if male else [0, 0, 0])) * 0.001).astype("f")
    )
    m.CreateFaceVertexCountsAttr([3] * len(faces))
    m.CreateFaceVertexIndicesAttr(np.array(faces, dtype="i").flatten())
    U.MaterialBindingAPI.Apply(m.GetPrim()).Bind(U.Material(s.GetPrimAtPath(material)))
for p in [inst + "/Shoulder"] + [cover + f"/SleeveProxy/Part{i:02}" for i in range(32)]:
    X.PhysxCollisionAPI(s.GetPrimAtPath(p)).CreateContactOffsetAttr(0.000003)
# Keep collisions for seating and axial alignment. Constrain screw lead with PhysX, not contact friction.
P.ArticulationRootAPI.Apply(s.GetPrimAtPath(assembly))
api = X.PhysxArticulationAPI.Apply(s.GetPrimAtPath(assembly))
api.CreateSleepThresholdAttr(0.0)
api.CreateEnabledSelfCollisionsAttr(False)
api.CreateSolverPositionIterationCountAttr(32)
api.CreateSolverVelocityIterationCountAttr(4)


def link(name):
    p = G.Xform.Define(s, assembly + "/Links/" + name)
    p.AddTranslateOp().Set((0, cy / 1000, seat / 1000))
    p.AddOrientOp().Set(Gf.Quatf(1))
    P.RigidBodyAPI.Apply(p.GetPrim())
    m = P.MassAPI.Apply(p.GetPrim())
    m.CreateMassAttr(0.005)
    m.CreateDiagonalInertiaAttr((1e-6, 1e-6, 1e-6))
    m.CreateCenterOfMassAttr((0, 0, 0))
    return str(p.GetPath())


anchor = link("Anchor")
guide = link("Guide")


def joint(cls, name, a, b, limit):
    j = cls.Define(s, assembly + "/Joints/" + name)
    if a:
        j.CreateBody0Rel().SetTargets([a])
    j.CreateBody1Rel().SetTargets([b])
    j.CreateLocalPos0Attr((0, 0, 0) if a else (0, cy * 0.001, seat * 0.001))
    j.CreateLocalPos1Attr((0, 0, 0))
    if limit:
        j.CreateAxisAttr("Z")
        j.CreateLowerLimitAttr(0)
        j.CreateUpperLimitAttr(limit)
    return j


joint(P.FixedJoint, "Fixed", None, anchor, 0)
axial = joint(P.PrismaticJoint, "Lift", anchor, guide, travel / 1000)
spin = joint(P.RevoluteJoint, "Turn", guide, cover, 360 * turns)
drive = P.DriveAPI.Apply(spin.GetPrim(), "angular")
drive.CreateTargetPositionAttr(0.0)
drive.CreateStiffnessAttr(0.08)
drive.CreateDampingAttr(0.0012)
drive.CreateMaxForceAttr(0.20)
mimic = X.PhysxMimicJointAPI.Apply(axial.GetPrim(), "rotX")
mimic.CreateReferenceJointRel().SetTargets([spin.GetPath()])
mimic.CreateReferenceJointAxisAttr("rotX")
mimic.CreateGearingAttr(-pitch / 360000.0)
mimic.CreateOffsetAttr(0.0)
s.GetRootLayer().Save()
f = Usd.Stage.CreateNew(str(Path("ThreadedFull.usda").resolve()))
f.GetRootLayer().subLayerPaths = ["./Threaded.usda"]
f.SetDefaultPrim(f.GetPrimAtPath("/World"))
G.SetStageMetersPerUnit(f, 1)
G.SetStageUpAxis(f, "Z")
Sdf.CreatePrimInLayer(f.GetRootLayer(), "/World")
src = Sdf.Layer.FindOrOpen(str(Path("FullRack.usda").resolve()))
for i in range(2, 13):
    path = f"/World/Tube{i:02d}"
    Sdf.CopySpec(src, path, f.GetRootLayer(), path)
f.GetRootLayer().Save()
