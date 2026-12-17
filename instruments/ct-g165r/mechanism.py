from pxr import Gf, UsdPhysics
import math, numpy as np


def support(stage, angle):
    a = math.radians(angle)
    start = Gf.Vec3d(-0.128, -0.007, 0.245)
    end = Gf.Vec3d(
        -0.128,
        0.05004 - 0.0889 * math.cos(a) - 0.00756 * math.sin(a),
        0.258 + 0.0889 * math.sin(a) - 0.00756 * math.cos(a),
    )
    vec = end - start
    for name, low, high in [("Barrel", 0, 0.56), ("Rod", 0.55, 1)]:
        mat = Gf.Matrix4d().SetScale(
            Gf.Vec3d(1, 1, vec.GetLength() * (high - low))
        ) * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), vec.GetNormalized()))
        mat.SetTranslateOnly(start + vec * ((high + low) / 2))
        stage.GetPrimAtPath("/World/" + name).GetAttribute("xformOp:transform").Set(mat)


class Door:
    def __init__(self, stage, body):
        self.stage = stage
        self.body = body
        self.drive = UsdPhysics.DriveAPI.Get(
            stage.GetPrimAtPath("/World/Hinge"), "angular"
        )
        self.state = "Locked"
        self.force = 0
        self.angle = 0
        self.target = 0
        self.set_drive(0, 2, 0.075)

    def set_drive(self, pos, k, b):
        self.target = pos
        self.drive.GetStiffnessAttr().Set(k)
        self.drive.GetDampingAttr().Set(b)
        self.drive.GetTargetPositionAttr().Set(-pos)

    def release(self, *args):
        if self.state == "Locked":
            self.state = "Released"
            self.set_drive(1.65, 0.045, 0.009)

    def nudge(self, *args):
        if self.state == "Released":
            self.force = 60

    def close(self, *args):
        if self.state in ("Open", "Released", "Rising"):
            self.force = 0
            self.state = "Closing"
            self.set_drive(self.angle, 0.14, 0.019)

    def step(self, dt):
        q = self.body.get_world_poses()[1][0]
        self.angle = ang = -math.degrees(2 * math.atan2(q[1], q[0]))
        if self.state == "Released" and ang >= 3.15:
            self.state = "Rising"
            self.force = 0
            self.set_drive(ang, 0.14, 0.019)
        if self.state == "Rising":
            self.target = min(64.475, self.target + dt * 47)
            if ang > 64.4:
                self.state = "Open"
                self.set_drive(64.475, 0.14, 0.019)
        if self.state == "Closing":
            self.target = max(0, self.target - dt * 42)
            if ang < 0.06 and self.target == 0:
                self.state = "Locked"
                self.set_drive(0, 2, 0.075)
        if self.state in ("Closing", "Rising"):
            self.drive.GetTargetPositionAttr().Set(-self.target)
        if self.force > 0:
            self.body.apply_forces_and_torques_at_pos(
                forces=np.array([[0, 0, 1.5]], dtype="f"),
                positions=np.array([[0, -0.25, 0.265]], dtype="f"),
            )
            self.force -= 1
