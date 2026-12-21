import json, os, traceback
from pathlib import Path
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
    import cv2, omni.replicator.core as rep
    from omni.kit.viewport.utility import get_active_viewport
    from pxr import UsdGeom as G, UsdLux, Gf
    from tool_eval.domains import Bench
    from tool_eval import episode51

    root = Path(os.getenv("PROBE_OUT", "records/access")).resolve()

    def capture(w, s, i):
        global vp, rp, ann
        if i == 0:
            vp = get_active_viewport()
            vp.set_texture_resolution((1440, 900))
            rp = vp.get_render_product_path()
            ann = rep.AnnotatorRegistry.get_annotator("rgb")
            ann.attach([rp])
            light = UsdLux.DomeLight.Define(s, "/World/Sky")
            light.CreateIntensityAttr(850.0)
            light.CreateColorAttr((0.86, 0.92, 1.0))
            key = UsdLux.DistantLight.Define(s, "/World/Sun")
            key.CreateIntensityAttr(1300.0)
            key.AddRotateXYZOp().Set((35, -25, -25))

            focus = (0.48, 0, 0.24)
            view = dict(
                H1=(0.04, -0.44, 0.66),
                H2=(0.61, -0.27, 0.65),
                H3=(0.71, -0.32, 0.67),
                I1=(0.57, -0.37, 0.73),
                I2=(0.66, -0.33, 0.66),
                I3=(0.68, -0.31, 0.65),
            )[task]
            for name, eye, target, fl in [
                ("Scene", view, focus, 21 if task == "H1" else 32),
                ("Top", (0.515, -0.145, 0.43), (0.48, 0, 0.24), 56),
                ("Wide", (1.02, -1.14, 0.88), (0.297, 0, 0.36), 25),
            ]:
                cam = G.Camera.Define(s, "/World/" + name)
                cam.CreateFocalLengthAttr(fl)
                cam.CreateClippingRangeAttr((0.001, 20))
                cam.MakeMatrixXform().Set(
                    Gf.Matrix4d()
                    .SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
                    .GetInverse()
                )
        if i == 0:
            vp.camera_path = "/World/Top"
            for _ in range(32):
                w.render()
            cv2.imwrite(
                str(folder / "target.jpg"),
                cv2.cvtColor(ann.get_data(), cv2.COLOR_RGBA2BGR),
            )
        if i == 780:
            from pxr import UsdPhysics as P

            root = s.GetPrimAtPath("/World/Housing")
            for k, obj in enumerate(list(root.GetChildren())):
                G.Imageable(obj).MakeInvisible()
                if obj.HasAPI(P.CollisionAPI):
                    pos = list(obj.GetAttribute("xformOp:translate").Get())
                    sz = list(obj.GetAttribute("xformOp:scale").Get())
                    lo, hi = pos[0] - sz[0] / 2, pos[0] + sz[0] / 2
                    if task in ("I2", "I3") and lo > 0.48001:
                        continue
                    cut = (
                        0.48
                        + dict(
                            H1=0.003, H2=0.026, H3=0.001, I1=0.010, I2=0.006, I3=0.004
                        )[task]
                    )
                    if lo >= cut:
                        continue
                    hi = min(hi, cut)
                    pos[0] = (hi + lo) / 2
                    sz[0] = hi - lo
                    b = G.Cube.Define(s, "/World/Slice" + str(k))
                    b.CreateSizeAttr(1)
                    b.AddTranslateOp().Set(Gf.Vec3d(*pos))
                    b.AddScaleOp().Set(Gf.Vec3f(*sz))
                    b.CreateDisplayColorAttr(
                        [
                            (0.055, 0.26, 0.27)
                            if task[0] == "H"
                            else (0.115, 0.205, 0.325)
                        ]
                    )
            cam = G.Camera.Define(s, "/World/Cross")
            cam.CreateFocalLengthAttr(41 if task in ("H1", "I1") else 55)
            cam.CreateClippingRangeAttr((0.001, 20))
            center = 0.229 if task in ("H1", "I1") else 0.241
            eye = Gf.Vec3d(0.655, 0.001, center + 0.002)
            cam.MakeMatrixXform().Set(
                Gf.Matrix4d()
                .SetLookAt(eye, Gf.Vec3d(0.48, 0, center), Gf.Vec3d(0, 0, 1))
                .GetInverse()
            )
            vp.camera_path = "/World/Cross"
            for _ in range(32):
                w.render()
        if i in (0, 216, 528):
            vp.camera_path = "/World/" + {0: "Scene", 216: "Wide", 528: "Scene"}[i]
            for _ in range(30 if i == 0 else 12):
                w.render()
        for _ in range(3):
            w.render()
        frame = ann.get_data()
        if not frame.size:
            raise RuntimeError("empty camera frame")
        if not cv2.imwrite(
            str(folder / f"{i:04}.jpg"),
            cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR),
            [1, 96],
        ):
            raise OSError(folder)

    for task in os.getenv("TASKS", "H1 H2 H3 I1 I2 I3").split():
        print("BEGIN", task, flush=True)
        if task not in {"H1", "H2", "H3", "I1", "I2", "I3"}:
            raise ValueError(task)
        folder = root / task
        (folder / "trajectories").mkdir(parents=True)
        c = json.loads(Bench.config.read_text())
        c.update(access_probe=True, level=1, jitter_m=0.0, deck=0.24, fixture_x=0.48)
        c.update(
            name=task,
            depth=dict(H1=0.034, H2=0.0086, H3=0.009, I1=0.0279, I2=0.006, I3=0.004)[
                task
            ],
            cell=dict(kind=task, direction=[0, 0, 1], goal=0.02),
        )
        r, e = episode51.episode(
            app, c, (task, "bare", "standard", "01"), folder, gui=True, capture=capture
        )
        ann.detach([rp])
        print("FINAL", task, r, flush=True)
        (folder / "result.json").write_text(json.dumps(dict(success=r.success, **e)))
except Exception:
    traceback.print_exc()
    raise
finally:
    app.close()
