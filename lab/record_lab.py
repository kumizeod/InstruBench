import sys
import os
import json
import traceback
from pathlib import Path

here = Path(__file__).resolve().parent
D = Path(os.environ.get("LAB_FRAMES", "frames")).resolve()
D.mkdir(exist_ok=True, parents=True)
root = here.parent
sys.path[:0] = [str(here), str(root)]
from isaacsim import SimulationApp

app = SimulationApp(
    dict(
        headless=False,
        multi_gpu=False,
        width=1440,
        height=900,
        window_width=1850,
        window_height=1190,
        anti_aliasing=3,
    )
)
try:
    import cv2
    import omni.replicator.core as rep
    import omni.usd
    from omni.kit.viewport.utility import get_active_viewport
    from pxr import UsdGeom as G, UsdLux, Gf
    from environment import Env
    from tasks import expert

    env = Env(app, True)

    def camera(name, eye, target, fl):
        s = omni.usd.get_context().get_stage()
        cam = G.Camera.Define(s, "/World/" + name)
        cam.CreateFocalLengthAttr(fl)
        cam.CreateClippingRangeAttr((0.001, 20))
        mat = (
            Gf.Matrix4d()
            .SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
            .GetInverse()
        )
        cam.MakeMatrixXform().Set(mat)

    def init(t):
        global vp, ann, rp
        vp = get_active_viewport()
        vp.set_texture_resolution((1440, 900))
        rp = vp.get_render_product_path()
        ann = rep.AnnotatorRegistry.get_annotator("rgb")
        ann.attach([rp])
        s = omni.usd.get_context().get_stage()
        light = UsdLux.DomeLight.Define(s, "/World/ShowSky")
        light.CreateIntensityAttr(330.0)
        light.CreateColorAttr((0.86, 0.92, 1.0))
        camera("RotorCam", (0.26, -0.485, 0.58), (0.031, -0.098, 0.218), 31)
        camera("TubeCam", (0.17, -0.42, 0.52), (0.022, -0.094, 0.238), 32)
        if t == "pan":
            edge = G.Cube.Define(s, "/World/Device/Links/right_door/Visuals/EdgeMarker")
            edge.CreateSizeAttr(1)
            edge.AddTranslateOp().Set((0, -0.101, 0))
            edge.AddScaleOp().Set((0.0035, 0.003, 0.249))
            edge.CreateDisplayColorAttr([(0.015, 0.48, 0.54)])
        camera("PanCam", (0.72, 0.049, 0.53), (0.07, 0.049, 0.102), 27)
        camera("XYCam", (0.39, -0.65, 0.325), (0.048, -0.041, 0.159), 28)

    def shot(w, name, cam=None, warm=3):
        if cam:
            vp.camera_path = "/World/" + cam
        for _ in range(warm):
            w.render()
        a = ann.get_data()
        if a is None or not a.size:
            raise RuntimeError("no frame")
        cv2.imwrite(
            str(D / (name + ".jpg")), cv2.cvtColor(a, cv2.COLOR_RGBA2BGR), [1, 96]
        )

    def end():
        ann.detach([rp])

    for t in os.getenv("SCENES", "door lid insert remove stage plate pan").split():
        print("SHOW", t, flush=True)
        (D / (t + ".json")).unlink(missing_ok=True)
        o = env.reset(t, 0)
        w = env.world
        init(t)
        cams = dict(
            door=["Touch", "Front"],
            lid=["RotorCam", "Detail"],
            insert=["Seat", "TubeCam"],
            remove=["Seat", "TubeCam"],
            stage=["Overview", "Controls", "XYCam"],
            plate=["Overview", "Fit"],
            pan=["Overview", "PanCam"],
        )[t]
        for j, cam in enumerate(cams):
            shot(w, t + "_" + cam, cam, 32 if j == 0 else 12)
        trace = [o]
        shot(w, t + "000", warm=6)
        while not env.done:
            act = expert(o)
            if t == "stage" and o["step"] < 10:
                act["knobs_deg"][1] = 0
            o, r, done, info = env.step(act)
            trace.append(o)
            shot(w, t + f"{len(trace) - 1:03d}")
        print("PASS?", t, r, info, flush=True)
        if not r:
            raise RuntimeError(t)
        if t == "door":
            env.door.nudge()
            for i in range(56):
                env.advance(24)
                trace.append(env.observe())
                shot(w, t + f"{len(trace) - 1:03d}")
                if env.door.state == "Open":
                    break
        (D / (t + ".json")).write_text(json.dumps(dict(success=bool(r), trace=trace)))
        shot(w, t + "_end", warm=10)
        end()
    env.close()
except Exception:
    traceback.print_exc()
    app.close()
    raise
else:
    app.close()
