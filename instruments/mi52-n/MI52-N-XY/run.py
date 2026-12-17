from pathlib import Path
import os, sys, json, traceback

os.chdir(Path(__file__).resolve().parent)
from isaacsim import SimulationApp

gui = "--gui" in sys.argv
movie = "--movie" in sys.argv
app = SimulationApp(dict(headless=not gui, multi_gpu=False, width=960, height=720))
try:
    import numpy as np
    from isaacsim.core.utils.stage import open_stage, is_stage_loading
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import UsdGeom
    import omni.usd

    assert open_stage(str(Path("MI52-N-XY.usdc").resolve()))
    while is_stage_loading():
        app.update()
    world = World(physics_dt=1 / 240, rendering_dt=1 / 60, stage_units_in_meters=1)
    xy = world.scene.add(SingleArticulation("/World/XY", name="xy"))
    world.reset()
    names = xy.dof_names
    print("AXES", names, flush=True)
    ids = np.array([names.index(k + "Turn") for k in ("LowerX", "UpperY")])

    def apply(angles):
        xy.apply_action(
            ArticulationAction(joint_indices=ids, joint_positions=np.deg2rad(angles))
        )

    def state():
        q = dict(zip(names, xy.get_joint_positions()))
        return np.array(
            [
                np.rad2deg(q["LowerXTurn"]),
                np.rad2deg(q["UpperYTurn"]),
                1000 * q["SlideX"],
                1000 * q["SlideY"],
            ]
        )

    def test():
        import omni.replicator.core as rep
        from PIL import Image

        product = rep.create.render_product("/World/Controls", (960, 720))
        rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        rgb.attach([product])
        for _ in range(35):
            world.render()

        def capture(name):
            for _ in range(80):
                world.render()
                a = rgb.get_data()
                if a.ndim == 3 and a.dtype == np.uint8:
                    Image.fromarray(a).save(name)
                    return
            raise RuntimeError("No camera frame")

        for _ in range(300):
            world.step(render=False)
        print("REST", state(), flush=True)
        capture("center.png")
        prev = np.zeros(2)
        results = []
        if movie:
            import subprocess, shutil

            ff = shutil.which("ffmpeg")
            if not ff:
                try:
                    import imageio_ffmpeg

                    ff = imageio_ffmpeg.get_ffmpeg_exe()
                except ImportError:
                    ff = str(
                        next(
                            (Path.home() / "miniconda3/envs").glob(
                                "*/lib/python*/site-packages/imageio_ffmpeg/binaries/ffmpeg-linux*"
                            )
                        )
                    )
            pipe = subprocess.Popen(
                [
                    ff,
                    "-loglevel",
                    "error",
                    "-y",
                    "-f",
                    "rawvideo",
                    "-pix_fmt",
                    "rgb24",
                    "-s",
                    "960x720",
                    "-framerate",
                    "24",
                    "-i",
                    "-",
                    "-c:v",
                    "libx264",
                    "-crf",
                    "16",
                    "-pix_fmt",
                    "yuv420p",
                    "-movflags",
                    "+faststart",
                    "MI52-N-motion.mp4",
                ],
                stdin=subprocess.PIPE,
            )
        trace = []
        for k, target in enumerate(
            [[150, 0], [-150, 0], [0, 0], [0, 150], [0, -150], [100, 90], [0, 0]]
        ):
            target = np.array(target)
            for i in range(360):
                t = min(1.0, (i + 1) / 285)
                apply(prev + (target - prev) * t * t * (3 - 2 * t))
                world.step(render=False)
                trace.append(state())
                if movie and i % 10 == 0:
                    world.render()
                    pipe.stdin.write(rgb.get_data()[:, :, :3].tobytes())
            prev = target
            value = state()
            print("MEASURE", target, value, flush=True)
            results.append(dict(degrees=target.tolist(), actual=value.tolist()))
            for _ in range(6):
                world.render()
            capture(f"pose{k}.png")
        if movie:
            pipe.stdin.close()
            assert pipe.wait() == 0
        trace = np.array(trace)
        np.savetxt(
            "trace.csv",
            trace,
            delimiter=",",
            header="lower_deg,upper_deg,x_mm,y_mm",
            comments="",
        )
        max_error = float(
            np.abs(trace[:, 2:] - trace[:, :2] * [25 / 150, 20 / 150]).max()
        )
        ok = max_error < 0.1 and all(
            np.max(
                np.abs(
                    np.array(r["actual"][2:])
                    - np.array(r["degrees"]) * [25 / 150, 20 / 150]
                )
            )
            < 0.1
            for r in results
        )
        Path("test.json").write_text(
            json.dumps(
                dict(passed=bool(ok), max_coupling_error_mm=max_error, poses=results),
                indent=2,
            )
        )
        print("PASS" if ok else "FAIL", max_error, flush=True)
        assert ok

    if gui:
        from controls import interact

        interact(app, world, apply, state, "--smoke" in sys.argv)
    else:
        test()
except Exception:
    traceback.print_exc()
    raise
finally:
    app.close()
