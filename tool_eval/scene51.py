"""Compose the test cell in memory. No asset files are overwritten."""

from pathlib import Path
import math
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics, PhysxSchema, Gf, UsdShade, Sdf

G, P, X = UsdGeom, UsdPhysics, PhysxSchema
ROOT = Path(__file__).resolve().parents[1]


def robot(s, home, c):
    r = UsdGeom.Xform.Define(s, "/World/SR5")
    r.GetPrim().GetReferences().AddReference(
        str(ROOT / "robot/sr5_rg75/usd/xMateSR5_RG75/xMateSR5_RG75.usda")
    )

    r.GetPrim().GetVariantSet("Physics").SetVariantSelection("physx")
    for p in list(s.Traverse()):
        if p.IsInstance():
            p.SetInstanceable(False)
    for p in s.Traverse():
        if p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint):
            angular = p.IsA(UsdPhysics.RevoluteJoint)
            i = int(p.GetName()[-1]) - 1 if angular else 6
            val = float(home[i])
            child = s.GetPrimAtPath(UsdPhysics.Joint(p).GetBody1Rel().GetTargets()[0])
            if angular:
                val *= 180 / 3.141592653589793
                axis = [
                    Gf.Vec3d.ZAxis(),
                    Gf.Vec3d.YAxis(),
                    -Gf.Vec3d.YAxis(),
                    Gf.Vec3d.ZAxis(),
                    -Gf.Vec3d.YAxis(),
                    Gf.Vec3d.ZAxis(),
                ][i]
                child.GetAttribute("xformOp:orient").Set(
                    Gf.Quatf(Gf.Rotation(axis, val).GetQuat())
                )
            else:
                tr = child.GetAttribute("xformOp:translate")
                tr.Set(
                    tr.Get()
                    + Gf.Vec3d(0, val if "left" in child.GetName() else -val, 0)
                )
            UsdPhysics.DriveAPI.Get(
                p, "angular" if angular else "linear"
            ).CreateTargetPositionAttr(val)
    # Isaac 5.1 requires independent world-space transforms for nested rigid bodies.
    cache = UsdGeom.XformCache()
    poses = [
        (p, cache.GetLocalToWorldTransform(p))
        for p in s.Traverse()
        if p.HasAPI(UsdPhysics.RigidBodyAPI)
    ]
    for p, m in poses:
        x = UsdGeom.Xformable(p)
        x.SetResetXformStack(True)
        p.GetAttribute("xformOp:translate").Set(
            m.ExtractTranslation()
        ) if p.HasAttribute("xformOp:translate") else x.AddTranslateOp().Set(
            m.ExtractTranslation()
        )
        if p.HasAttribute("xformOp:orient"):
            p.GetAttribute("xformOp:orient").Set(Gf.Quatf(m.ExtractRotationQuat()))
        else:
            x.AddOrientOp().Set(Gf.Quatf(m.ExtractRotationQuat()))
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            p.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    UsdPhysics.ArticulationRootAPI.Apply(r.GetPrim())
    s.GetPrimAtPath("/World/SR5/Physics/root_joint").GetRelationship(
        "physics:body0"
    ).SetTargets([])
    for p in Usd.PrimRange(r.GetPrim()):
        if p.HasAPI(P.RigidBodyAPI):
            X.PhysxRigidBodyAPI.Apply(p).CreateDisableGravityAttr(
                c["robot_gravity_compensation"]
            )
        if p.IsA(P.PrismaticJoint):
            drive = P.DriveAPI.Get(p, "linear")
            drive.CreateStiffnessAttr(c["finger_k"])
            drive.CreateDampingAttr(c["finger_d"])
            drive.CreateMaxForceAttr(c["finger_limit_n"])
    art = X.PhysxArticulationAPI.Apply(r.GetPrim())
    art.CreateSolverPositionIterationCountAttr(c["iterations"][0])
    art.CreateSolverVelocityIterationCountAttr(c["iterations"][1])
    art.CreateSleepThresholdAttr(c["sleep_threshold"])
    return next(
        str(p.GetPath())
        for p in Usd.PrimRange(r.GetPrim())
        if p.GetName() == "rg75_gripper_base" and p.HasAPI(P.RigidBodyAPI)
    )


def bench_base(s, c, design, case):
    def box(name, size, pos):
        b = G.Cube.Define(s, "/World/" + name)
        b.CreateSizeAttr(1)
        b.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
        b.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
        b.CreateDisplayColorAttr(
            [(0.08, 0.48, 0.75) if name.startswith("Tool") else (0.3, 0.34, 0.38)]
        )
        P.CollisionAPI.Apply(b.GetPrim())

    box("Table", (1.2, 1, 0.04), (0.42, 0, -0.02))
    box("Witness", (0.015,) * 3, (0.9, -0.38, 0.0075))
    witness = s.GetPrimAtPath("/World/Witness")
    P.RigidBodyAPI.Apply(witness)
    P.MassAPI.Apply(witness).CreateMassAttr(c["witness_mass"])
    if design != "bare":
        x, _, z = c["pickup"]
        sx, sy, sz = c["tool_handle"]
        for i, sign in enumerate([-1, 1]):
            h = z - sz / 2
            box(
                "Stand" + str(i),
                (*c["stand_post_size"], h),
                (x, sign * c["stand_y"], h / 2),
            )
        tool = G.Xform.Define(s, "/World/Tool")
        dx = (
            0
            if case == 1
            else np.random.default_rng(c["seed"] + case).uniform(
                -c["jitter_m"], c["jitter_m"]
            )
        )
        tool.AddTranslateOp().Set((x + dx, 0, z + c["tip_margin"]))
        tool.AddOrientOp().Set(Gf.Quatf(1))
        tp = tool.GetPrim()
        P.RigidBodyAPI.Apply(tp)
        from .tools51 import populate

        populate(s, tp, c, design, box)
    mat = UsdShade.Material.Define(s, "/World/GripMaterial")
    m = P.MaterialAPI.Apply(mat.GetPrim())
    m.CreateStaticFrictionAttr(c["friction"][0])
    m.CreateDynamicFrictionAttr(c["friction"][1])
    m.CreateRestitutionAttr(c["restitution"])
    for p in s.Traverse():
        path = str(p.GetPath())
        if p.HasAPI(P.RigidBodyAPI):
            X.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.0)
            rb = X.PhysxRigidBodyAPI.Apply(p)
            rb.CreateSleepThresholdAttr(c["sleep_threshold"])
            rb.CreateSolverPositionIterationCountAttr(c["iterations"][0])
            rb.CreateSolverVelocityIterationCountAttr(c["iterations"][1])
        if p.HasAPI(P.CollisionAPI) and (
            path.startswith("/World/Tool")
            or path.startswith("/World/SR5")
            or "Stand" in path
        ):
            shape = X.PhysxCollisionAPI.Apply(p)
            shape.CreateRestOffsetAttr(c["rest_offset"])
            shape.CreateContactOffsetAttr(c["contact_offset"])
            if "finger_pad" in path or "/Tool/" in path:
                UsdShade.MaterialBindingAPI.Apply(p).Bind(
                    mat, materialPurpose="physics"
                )
