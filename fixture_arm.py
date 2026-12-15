"""Construct a generic test articulation for USD packaging tests only."""

from pxr import Usd, UsdGeom as G, UsdPhysics as P, Gf
from pathlib import Path
import sys


def make(file):
    s = Usd.Stage.CreateNew(str(file))
    G.SetStageMetersPerUnit(s, 1)
    G.SetStageUpAxis(s, "Z")
    robot = G.Xform.Define(s, "/Robot")
    s.SetDefaultPrim(robot.GetPrim())
    points = [(0, 0, 0), (0, 0, 0.16), (0, 0, 0.48), (0.28, 0, 0.48)]
    sizes = [
        (0.15, 0.15, 0.16),
        (0.085, 0.085, 0.32),
        (0.28, 0.07, 0.07),
        (0.19, 0.06, 0.06),
    ]
    for i, (p, size) in enumerate(zip(points, sizes)):
        path = "/Robot/link" + str(i)
        b = G.Xform.Define(s, path)
        b.AddTranslateOp().Set(Gf.Vec3d(*p))
        P.RigidBodyAPI.Apply(b.GetPrim())
        P.MassAPI.Apply(b.GetPrim()).CreateMassAttr(1.0)
        v = G.Cube.Define(s, path + "/Shell")
        v.CreateSizeAttr(1)
        v.AddTranslateOp().Set(
            Gf.Vec3d(0, 0, size[2] / 2) if i < 2 else Gf.Vec3d(size[0] / 2, 0, 0)
        )
        v.AddScaleOp().Set(Gf.Vec3f(*size))
        v.CreateDisplayColorAttr(
            [Gf.Vec3f(0.13, 0.35, 0.49) if i % 2 == 0 else Gf.Vec3f(0.84, 0.86, 0.88)]
        )
        P.CollisionAPI.Apply(v.GetPrim())
        if i == 0:
            j = P.FixedJoint.Define(s, "/Robot/base_mount")
            P.ArticulationRootAPI.Apply(j.GetPrim())
        else:
            j = P.RevoluteJoint.Define(s, "/Robot/j" + str(i))
            j.CreateAxisAttr("Z" if i == 1 else "Y")
            j.CreateBody0Rel().SetTargets(["/Robot/link" + str(i - 1)])
            j.CreateLocalPos0Attr(Gf.Vec3f(*[a - b for a, b in zip(p, points[i - 1])]))
            j.CreateLowerLimitAttr(-114.59)
            j.CreateUpperLimitAttr(114.59)
            d = P.DriveAPI.Apply(j.GetPrim(), "angular")
            d.CreateStiffnessAttr(25)
            d.CreateDampingAttr(2)
            d.CreateMaxForceAttr(70)
        j.CreateBody1Rel().SetTargets([path])
    s.GetRootLayer().Save()


if __name__ == "__main__":
    make(Path(sys.argv[1]))
