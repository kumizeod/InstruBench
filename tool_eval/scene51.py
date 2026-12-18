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
            X.PhysxRigidBodyAPI.Apply(p).CreateDisableGravityAttr(c["robot_gravity_compensation"])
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


def tube_colliders(stage, path, c):
    # Use faceted convex cylinders so 5.1 can resolve faces for triangle-mesh contact reports.
    from pxr import UsdGeom as G

    for part in ("Barrel", "Cap"):
        src = G.Cylinder(stage.GetPrimAtPath(path + "/" + part))
        h = src.GetHeightAttr().Get() / 2
        r = src.GetRadiusAttr().Get()
        z0 = src.GetPrim().GetAttribute("xformOp:translate").Get()[2]
        n = c["tube_hull_sides"]
        m = G.Mesh.Define(stage, path + "/" + part + "Hull")
        m.CreatePointsAttr(
            [
                (r * math.cos(i * math.tau / n), r * math.sin(i * math.tau / n), z0 + z)
                for z in (-h, h)
                for i in range(n)
            ]
        )
        m.CreateSubdivisionSchemeAttr("none")
        m.CreateVisibilityAttr("invisible")
        m.CreateFaceVertexCountsAttr([n, n] + [4] * n)
        m.CreateFaceVertexIndicesAttr(
            list(reversed(range(n)))
            + list(range(n, n * 2))
            + [j for i in range(n) for j in (i, (i + 1) % n, n + (i + 1) % n, n + i)]
        )
        P.CollisionAPI.Apply(m.GetPrim())
        P.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr("convexHull")
        X.PhysxCollisionAPI.Apply(m.GetPrim()).CreateContactOffsetAttr(
            c["tube_contact_offset"]
        )
        src.GetPrim().SetActive(False)


def build(s, c, design, condition, case, home):
    G.SetStageMetersPerUnit(s, 1)
    G.SetStageUpAxis(s, "Z")
    G.Xform.Define(s, "/World")
    base = robot(s, home, c)
    s.GetRootLayer().subLayerPaths = [
        str(ROOT / "instruments/ct-g165r/CT-G165R-5.1.usda")
    ]
    scene = P.Scene.Get(s, "/World/physicsScene")
    scene.CreateGravityMagnitudeAttr(c["gravity"])
    X.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr(c["hz"])
    s.GetPrimAtPath("/World/RotorLid").SetActive(False)
    shift = Gf.Vec3d(c["fixture_x"] + 0.09343, 0, 0)
    G.Xformable(s.GetPrimAtPath("/World/Instrument")).AddTranslateOp().Set(shift)
    turn = Gf.Rotation(Gf.Vec3d.ZAxis(), -90)
    G.Xformable(s.GetPrimAtPath("/World/Instrument")).AddRotateZOp().Set(-90)
    source = Sdf.Layer.FindOrOpen(s.GetRootLayer().subLayerPaths[0])
    tubes = {}
    for name, idx in [("Tube01", 4), ("left", 5), ("right", 3)]:
        if name != "Tube01" and condition not in (name, "both"):
            continue
        path = "/World/" + name
        if name != "Tube01":
            with Sdf.ChangeBlock():
                Sdf.CopySpec(source, "/World/Tube01", s.GetRootLayer(), path)
                spec = s.GetRootLayer().GetPrimAtPath(path)
                spec.referenceList.explicitItems = [
                    Sdf.Reference(
                        str(ROOT / "instruments/ct-g165r/CT-G165R/Tube_5ml.usda")
                    )
                ]
        slot = s.GetPrimAtPath("/World/Instrument/Rotor/Slots/S%02d" % idx)
        q = slot.GetAttribute("xformOp:orient").Get()
        origin = turn.TransformDir(slot.GetAttribute("xformOp:translate").Get()) + shift
        q = Gf.Quatf(turn.GetQuat()) * q
        axis = Gf.Rotation(Gf.Quatd(q)).TransformDir(Gf.Vec3d.ZAxis())
        tube = s.GetPrimAtPath(path)
        tube.GetAttribute("xformOp:translate").Set(origin + c["tube_spawn_offset"] * axis)
        tube.GetAttribute("xformOp:orient").Set(q)
        tube_colliders(s, path, c)
        tubes[name] = (np.array(origin), np.array(axis))

    def box(name, size, pos, tilt=False):
        b = G.Cube.Define(s, "/World/" + name)
        b.CreateSizeAttr(1)
        b.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
        if tilt:
            b.AddRotateYOp().Set(30)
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
    specs = c["tools"][design]
    mass = P.MassAPI.Apply(tp)
    mass.CreateMassAttr(specs["mass"])
    mass.CreateCenterOfMassAttr(tuple(specs["com"]))
    mass.CreateDiagonalInertiaAttr(tuple(specs["inertia"]))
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
    return base, tubes
