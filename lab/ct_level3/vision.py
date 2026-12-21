"""Fixed table cameras and an eye-in-hand RGB-D camera for Isaac Sim 5.1."""

import numpy as np
from . import Observation, Frame, WIDTH, HEIGHT


def read_frame(rgb, depth):
    color = np.asarray(rgb.get_data())
    distance = np.asarray(depth.get_data(), dtype="<f4")
    if (
        color.shape not in ((HEIGHT, WIDTH, 4), (HEIGHT, WIDTH, 3))
        or color.dtype != np.uint8
    ):
        raise RuntimeError("missing RGB frame")
    if distance.shape not in ((HEIGHT, WIDTH), (HEIGHT, WIDTH, 1)) or not np.any(
        np.isfinite(distance) & (distance > 0)
    ):
        raise RuntimeError("missing depth frame")
    return Frame(color[:, :, :3].tobytes(), distance.tobytes())


class RGBD:
    def __init__(self, stage, task):
        import omni.replicator.core as rep
        from pxr import UsdGeom as G, UsdLux

        self.streams = []
        self.first = True
        center = np.array((0.0, -0.07, 0.22))
        UsdLux.DomeLight.Define(stage, "/World/Level3Sky").CreateIntensityAttr(750.0)

        def camera(path, eye, target, up):
            cam = G.Camera.Define(stage, path)
            cam.CreateFocalLengthAttr(14.0)
            cam.CreateHorizontalApertureAttr(22.0)
            cam.CreateVerticalApertureAttr(22.0 * HEIGHT / WIDTH)
            cam.CreateClippingRangeAttr((0.008, 5.0))
            transform = cam.MakeMatrixXform()
            self.point(transform, eye, target, up)
            product = rep.create.render_product(path, (WIDTH, HEIGHT))
            sensors = []
            self.streams.append((product, sensors))
            for name in ("rgb", "distance_to_camera"):
                sensor = rep.AnnotatorRegistry.get_annotator(name)
                sensor.attach([product.path])
                sensors.append(sensor)
            return transform

        try:
            for name, offset in (
                ("Overhead", (0.52, 0.29, 0.72)),
                ("Side", (0.50, -0.74, 0.46)),
            ):
                camera("/World/L3" + name, center + offset, center, (0, 0, 1))
            if task == "door":
                eye, aim = (0, -0.51, 0.25), (0, -0.17, 0.12)
            else:
                eye, aim = (0, -0.33, 0.46), center
            self.wrist = camera("/World/L3Wrist", eye, aim, (0, 0, 1))
        except BaseException:
            self.close()
            raise

    @staticmethod
    def point(op, eye, target, up):
        from pxr import Gf

        op.Set(
            Gf.Matrix4d()
            .SetLookAt(*(Gf.Vec3d(*map(float, v)) for v in (eye, target, up)))
            .GetInverse()
        )

    def virtual_wrist(self, position):
        # Lab has a virtual grasp frame instead of a physical RG75.
        self.point(self.wrist, position + (0, -0.18, 0.16), position, (0, 0, 1))

    def observe(self, world):
        for _ in range(16 if self.first else 3):
            world.render()
        self.first = False
        return Observation(*(read_frame(*sensors) for _, sensors in self.streams))

    def close(self):
        while self.streams:
            product, sensors = self.streams.pop()
            for sensor in sensors:
                sensor.detach([product.path])
            product.destroy()
