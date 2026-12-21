import sys
import os
import json
import time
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
        camera("PanCam", (0.57, -0.36, 0.362), (0.066, 0.066, 0.093), 26)
        camera("ArmCam", (0.57, -1.39, 0.83), (0.34, 0, 0.37), 29)
        camera("GripCam", (0.14, -0.66, 0.52), (0.514, 0, 0.296), 30)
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

    def arm():
        from isaacsim.core.api import World
        from tool_eval.episode51 import episode

        folder = D / ("arm" + str(int(time.time())))
        (folder / "trajectories").mkdir(parents=True)
        c = json.load(open(root / "tool_eval/configs/t03.json"))
        c.update(level=1, jitter_m=0.0)
        original = World.render
        count = 0

        def film(w):
            nonlocal count
            original(w)
            if not getattr(w, "_labshow_ready", False):
                return
            count += 1
            if count == 1:
                init("remove")
                vp.camera_path = "/World/ArmCam"
                for _ in range(20):
                    original(w)
            if count == 151:
                vp.camera_path = "/World/GripCam"
                for _ in range(9):
                    original(w)
            if count % 3 == 1:
                for _ in range(2):
                    original(w)
                a = ann.get_data()
                cv2.imwrite(
                    str(D / f"remove{count // 3:03d}.jpg"),
                    cv2.cvtColor(a, cv2.COLOR_RGBA2BGR),
                    [1, 96],
                )

        # Enable recording at the first actual joint command.
        from isaacsim.core.prims import SingleArticulation

        apply = SingleArticulation.apply_action

        def mark(a, *args, **kw):
            World.instance()._labshow_ready = True
            return apply(a, *args, **kw)

        World.render = film
        SingleArticulation.apply_action = mark
        try:
            r, e = episode(app, c, ("T03-out", "fork", "both", "01"), folder, gui=True)
            print("ARM RESULT", r, e["clear_step"], count, flush=True)
            (D / "remove.json").write_text(
                json.dumps(
                    dict(
                        success=r.success,
                        frames=(count + 2) // 3,
                        event=e,
                        seconds=r.time_s,
                        path=r.path_m,
                    )
                )
            )
        finally:
            World.render = original
            SingleArticulation.apply_action = apply
            if count:
                end()

    for t in os.getenv("SCENES", "door lid insert stage plate pan remove").split():
        print("SHOW", t, flush=True)
        (D / (t + ".json")).unlink(missing_ok=True)
        if t == "remove":
            env.close()
            arm()
            continue
        o = env.reset(t, 0)
        w = env.world
        init(t)
        cams = dict(
            door=["Touch", "Front"],
            lid=["RotorCam", "Detail"],
            insert=["Seat", "TubeCam"],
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
