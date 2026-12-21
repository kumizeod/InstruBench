"""Level 3 sensor boundary. Only detached public observations reach the policy."""

import numpy as np
from tool_eval.agent import Observation


class RGBD:
    def __init__(self, stage):
        import omni.replicator.core as rep
        from pxr import UsdGeom as G, UsdLux, Gf

        cam = G.Camera.Define(stage, "/World/AgentCamera")
        cam.CreateFocalLengthAttr(27)
        cam.CreateClippingRangeAttr((0.01, 5.0))
        cam.MakeMatrixXform().Set(
            Gf.Matrix4d()
            .SetLookAt(
                Gf.Vec3d(0.70, -0.46, 0.69), Gf.Vec3d(0.48, 0, 0.245), Gf.Vec3d(0, 0, 1)
            )
            .GetInverse()
        )
        UsdLux.DomeLight.Define(stage, "/World/Light").CreateIntensityAttr(850.0)
        self.product = rep.create.render_product(str(cam.GetPath()), (640, 480))
        self.rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self.depth = rep.AnnotatorRegistry.get_annotator("distance_to_camera")
        for annotator in (self.rgb, self.depth):
            annotator.attach([self.product])
        self.first = True

    def observe(self, w, instruction, arm):
        for _ in range(16 if self.first else 3):
            w.render()
        self.first = False
        rgb = np.asarray(self.rgb.get_data())
        depth = np.asarray(self.depth.get_data(), dtype="<f4")
        if rgb.shape not in ((480, 640, 4), (480, 640, 3)) or depth.size != 480 * 640:
            raise RuntimeError("missing camera frames")
        return Observation(
            instruction,
            tuple(arm.get_joint_positions().tolist()),
            rgb[:, :, :3].astype("uint8").tobytes(),
            (480, 640),
            depth.tobytes(),
        )

    def close(self):
        for annotator in (self.rgb, self.depth):
            annotator.detach([self.product])
        self.product.destroy()
