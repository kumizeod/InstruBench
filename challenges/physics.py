"""Dynamics for the six access scenes. The historical recording stays unchanged."""

from pxr import UsdGeom as G, UsdPhysics as P, Gf, PhysxSchema as X
from .protocol import TASKS


def configure(s, c, p, origin):
    task = c["name"]
    spec = TASKS[task]
    if spec.mode in ("turn", "press"):
        turn = spec.mode == "turn"
        joint = (P.RevoluteJoint if turn else P.PrismaticJoint).Define(
            s, "/World/TargetGuide"
        )
        joint.CreateBody1Rel().SetTargets([p.GetPath()])
        joint.CreateLocalPos0Attr(Gf.Vec3f(*origin))
        joint.CreateAxisAttr("Z")
        joint.CreateLowerLimitAttr(-3.0 if turn else -0.003)
        joint.CreateUpperLimitAttr(110.0 if turn else 0.0)
        drive = P.DriveAPI.Apply(joint.GetPrim(), "angular" if turn else "linear")
        drive.CreateStiffnessAttr(0.0 if turn else 140.0)
        drive.CreateDampingAttr(0.000003 if turn else 1.5)
        drive.CreateTargetPositionAttr(0.0)
    else:
        X.PhysxRigidBodyAPI.Apply(p).CreateDisableGravityAttr(False)
        if task == "I1":
            # Level landing shelf just beyond the open end of the T-slot.
            shelf = G.Cube.Define(s, "/World/Floor")
            shelf.CreateSizeAttr(1)
            shelf.AddTranslateOp().Set((0.657, 0, 0.208))
            shelf.AddScaleOp().Set((0.07, 0.06, 0.006))
            shelf.CreateDisplayColorAttr([(0.12, 0.28, 0.34)])
            P.CollisionAPI.Apply(shelf.GetPrim())
            X.PhysxCollisionAPI.Apply(shelf.GetPrim()).CreateContactOffsetAttr(0.00005)
            return
        if task == "H1":
            for i, sign in enumerate((-1, 1)):
                stop = G.Cube.Define(s, f"/World/Housing/Cradle{i}")
                stop.CreateSizeAttr(1)
                stop.AddTranslateOp().Set((0.48 + sign * 0.012, 0, 0.195))
                stop.AddScaleOp().Set((0.01, 0.007, 0.002))
                P.CollisionAPI.Apply(stop.GetPrim())
                X.PhysxCollisionAPI.Apply(stop.GetPrim()).CreateContactOffsetAttr(
                    0.00005
                )
        width, length, depth = {
            "H1": (0.38, 0.0079, 0.046),
            "H2": (0.066, 0.016, 0.01575),
            "I3": (0.010, 0.010, 0.0245),
        }[task]
        floor = G.Cube.Define(s, "/World/Floor")
        floor.CreateVisibilityAttr("invisible")
        floor.CreateSizeAttr(1)
        floor.AddTranslateOp().Set((0.48, 0, 0.24 - depth - 0.001))
        floor.AddScaleOp().Set((width, length, 0.002))
        P.CollisionAPI.Apply(floor.GetPrim())
        X.PhysxCollisionAPI.Apply(floor.GetPrim()).CreateContactOffsetAttr(0.00005)
