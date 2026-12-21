"""Enclosed bench mechanisms, SI. All targets passive. Only the arm receives commands."""

import numpy as np
from pxr import Gf, UsdGeom as G, UsdPhysics as P, PhysxSchema as X
from .scene51 import robot, bench_base
from .domains import ROOT, progress
from .contacts51 import ROBOT, PADS, pair, combinations_with_replacement
from scipy.spatial.transform import Rotation
from .perturb import GripTrace


def forbidden(bare):
    names = ROBOT + ["Target", "Housing", "Floor", "Witness", "Table", "Tool", "stand"]
    ok = {
        pair("Target", "Floor"),
        pair("Witness", "Table"),
        pair("Tool", "stand"),
        pair("Tool", "Target"),
    }
    ok.update(pair(p, "Tool") for p in PADS)
    if bare:
        ok.update(pair(p, "Target") for p in ROBOT)
    return [
        pair(i, j)
        for i, j in combinations_with_replacement(names, 2)
        if not (i in ROBOT and j in ROBOT) and pair(i, j) not in ok
    ]


def build(s, c, design, home):
    G.SetStageMetersPerUnit(s, 1)
    G.SetStageUpAxis(s, "Z")
    G.Xform.Define(s, "/World")
    base = robot(s, home, c)
    scene = P.Scene.Define(s, "/World/physicsScene")
    scene.CreateGravityDirectionAttr((0, 0, -1))
    scene.CreateGravityMagnitudeAttr(c["gravity"])
    X.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr(c["hz"])
    a = c["cell"]
    k = a["kind"]
    x = c["fixture_x"]
    z = c["deck"] - c["depth"]
    origin = (x, 0, z)
    target = G.Xform.Define(s, "/World/Target")
    target.AddTranslateOp().Set(origin)
    target.AddOrientOp().Set(Gf.Quatf(1))
    p = target.GetPrim()
    P.RigidBodyAPI.Apply(p)
    P.MassAPI.Apply(p).CreateMassAttr(0.02)
    X.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.0)
    X.PhysxRigidBodyAPI.Apply(p).CreateSleepThresholdAttr(0.0)

    if c.get("access_probe"):
        from challenges.geometry import decorate
        X.PhysxRigidBodyAPI.Apply(p).CreateDisableGravityAttr(True)
        decorate(s,c)
        if c.get("challenge_level"):
            from challenges.physics import configure
            configure(s,c,p,origin)
        bench_base(s,c,design,1)
        return base, {"Target": (np.array(origin), np.array(a["direction"]))}

    def box(name, size, pos, color=None):
        b = G.Cube.Define(s, "/World/" + name)
        b.CreateSizeAttr(1)
        b.AddTranslateOp().Set(Gf.Vec3d(*pos))
        b.AddScaleOp().Set(Gf.Vec3f(*size))
        if color:
            b.CreateDisplayColorAttr([color])
        else:
            b.CreateVisibilityAttr("invisible")
        P.CollisionAPI.Apply(b.GetPrim())
        X.PhysxCollisionAPI.Apply(b.GetPrim()).CreateContactOffsetAttr(0.00005)
        return b

    color = (
        (0.16, 0.38, 0.34) if k in ("lid", "washer", "button") else (0.16, 0.22, 0.32)
    )
    # Six solid sides, the top has a single narrow throat.
    slot = c["slot"]
    length = 0.132 if a["dx"] else 0.010
    for sign in (-1, 1):
        box(
            "Housing/rail" + str(sign + 1),
            (0.20, (0.14 - slot) / 2, 0.030),
            (x, sign * (0.14 + slot) / 4, c["deck"] - 0.015),
            color,
        )
        box(
            "Housing/end" + str(sign + 1),
            ((0.20 - length) / 2, slot, 0.030),
            (x + sign * (0.20 + length) / 4, 0, c["deck"] - 0.015),
            color,
        )
        box(
            "Housing/side" + str(sign + 1),
            (0.20, 0.012, 0.21),
            (x, sign * 0.064, 0.105),
            color,
        )
        box(
            "Housing/wall" + str(sign + 1),
            (0.012, 0.116, 0.21),
            (x + sign * 0.094, 0, 0.105),
            color,
        )
    box("Housing/base", (0.176, 0.116, 0.14), (x, 0, 0.070), color)
    part = G.Xform.Define(s, "/World/Target/CAD")
    part.GetPrim().GetReferences().AddReference(str(ROOT / "hardware" / (k + ".usda")))
    if k == "washer":
        box("Floor", (0.17, 0.11, 0.012), (x, 0, z - 0.00825), (0.25, 0.23, 0.21))
        for i in range(16):
            theta = i * np.pi / 8
            b = box(
                "Target/ring" + str(i),
                (0.0045, 0.0038, 0.0022),
                (0.00765 * np.cos(theta), 0.00765 * np.sin(theta), -0.0011),
            )
            # rotate before scaling
            b.ClearXformOpOrder()
            b.GetPrim().RemoveProperty("xformOp:translate")
            b.GetPrim().RemoveProperty("xformOp:scale")
            b.AddTranslateOp().Set(
                (0.00765 * np.cos(theta), 0.00765 * np.sin(theta), -0.0011)
            )
            b.AddRotateZOp().Set(float(i * 22.5))
            b.AddScaleOp().Set((0.0045, 0.0038, 0.0022))
    else:
        X.PhysxRigidBodyAPI.Apply(p).CreateDisableGravityAttr(True)
        rotary = k == "cam"
        j = (P.RevoluteJoint if rotary else P.PrismaticJoint).Define(
            s, "/World/GuideJoint"
        )
        j.CreateBody1Rel().SetTargets([p.GetPath()])
        j.CreateLocalPos0Attr(Gf.Vec3f(*origin))
        j.CreateAxisAttr("Z" if rotary or a["dz"] else "X")
        j.CreateLowerLimitAttr(-0.064 if not rotary else -5.0)
        j.CreateUpperLimitAttr(0.064 if not rotary else 95.0)
        drive = P.DriveAPI.Apply(j.GetPrim(), "angular" if rotary else "linear")
        drive.CreateStiffnessAttr(80 if a["dz"] else 0)
        drive.CreateDampingAttr(0.00001 if rotary else 1.0)
        drive.CreateTargetPositionAttr(0.0)
        if rotary:
            for sign in (-1, 1):
                box(
                    "Target/jaw" + str(sign + 1),
                    (0.012, 0.005, 0.005),
                    (0, sign * 0.00455, -0.0025),
                    (0.85, 0.43, 0.08),
                )
            part.AddTranslateOp().Set((0, 0, -0.005))
        else:
            width = 0.019 if k == "bearing" else 0.010
            box("Target/head", (width, width, 0.006), (0, 0, -0.003))
            if k == "lid":
                box(
                    "Target/cover",
                    (0.076, 0.085, 0.005),
                    (0, 0, -0.020),
                    (0.72, 0.50, 0.24),
                )
            if k == "bearing":
                box(
                    "Target/carriage",
                    (0.024, 0.032, 0.010),
                    (0, 0, -0.011),
                    (0.85, 0.43, 0.08),
                )
    bench_base(s, c, design, 1)
    return base, {"Target": (np.array(origin), np.array(a["direction"]))}


class Judge:
    def __init__(self, c, objects, views):
        self.c, self.views = c, views
        self.origin, self.axis = objects["Target"]
        self.track = GripTrace(c["nominal"], c["grip"])
        self.clear = self.touched = False
        self.peak = 0.0

    def read(self, f):
        c = self.c
        gp, g = pose(self.views["gripper"])
        u, v = pose(self.views["Target"])
        value = progress(c["cell"], u, self.origin, v.as_quat())
        self.peak = max(self.peak, value)
        detail = dict(
            gripper_q=g.as_quat().tolist(),
            target=u.tolist(),
            target_q=v.as_quat().tolist(),
            progress=value,
        )
        if "Tool" not in self.views:
            self.touched |= any(f.get(pair(side, "Target"), 0) > 0 for side in ROBOT)
            self.clear = value >= c["cell"]["goal"]
            return gp, dict(held=False, unsupported=False, goal=False), detail
        p, r = pose(self.views["Tool"])
        rel = (g.inv().apply(p - gp), (g.inv() * r).as_quat()[[3, 0, 1, 2]])
        pads = [f.get(pair("Tool", side), 0) for side in PADS]
        self.lifted = (
            getattr(self, "lifted", False)
            or p[2] > c["pickup"][2] + c["support_clearance"]
        )
        free = bool(self.lifted and not f.get(pair("Tool", "stand"), 0))
        held, metrics = self.track.read(rel, pads, free)
        self.touched |= f.get(pair("Tool", "Target"), 0) >= c["target_min_n"]
        self.clear = bool(value >= c["cell"]["goal"])
        goal = self.clear and self.touched
        return (
            gp,
            dict(held=held, unsupported=free, goal=goal, violation=False),
            dict(
                **detail,
                **metrics,
                tool=p.tolist(),
                tool_q=r.as_quat().tolist(),
                pads=pads,
            ),
        )


def rotation(q):
    return Rotation.from_quat(q[[1, 2, 3, 0]])


def pose(view):
    p, q = view.get_world_poses()
    if (
        p is None
        or q is None
        or p.shape != (1, 3)
        or q.shape != (1, 4)
        or not np.isfinite(p).all()
        or not np.isfinite(q).all()
    ):
        raise RuntimeError("pose unavailable")
    return p[0].astype(float), rotation(q[0])
