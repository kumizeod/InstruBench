import os, sys, json, math, traceback
from pathlib import Path

os.chdir(Path(__file__).parent)
old = "--old" in sys.argv
movie = "--movie" in sys.argv
tag = "old" if old else ("control" if movie else "new")
from isaacsim import SimulationApp

app = SimulationApp(dict(headless=True, multi_gpu=False, width=1080, height=810))
try:
    import numpy as np
    from isaacsim.core.utils.stage import open_stage, is_stage_loading
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.types import ArticulationAction
    from scipy.spatial.transform import Rotation
    import omni.replicator.core as rep
    from PIL import Image
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools

    assert open_stage(
        str(Path("original-test.usdc" if old else "MI52-N-6Well.usdc").resolve())
    )
    while is_stage_loading():
        app.update()
    world = World(physics_dt=1 / 240, rendering_dt=1 / 60, stage_units_in_meters=1)
    xy = world.scene.add(SingleArticulation("/World/XY", name="xy"))
    plate = world.scene.add(SingleRigidPrim("/World/Plate", name="plate"))
    world.reset()
    ids = np.array([xy.dof_names.index(k + "Turn") for k in ("LowerX", "UpperY")])
    si = [xy.dof_names.index("Slide" + a) for a in "XY"]
    product = rep.create.render_product("/World/Fit", (1080, 810))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach([product])

    def shot(name):
        for i in range(60):
            world.render()
            f = rgb.get_data()
            if i >= 15 and f.ndim == 3 and f.dtype == np.uint8:
                Image.fromarray(f).save(tag + "_" + name + ".png")
                return
        raise RuntimeError("RGB")

    def measure():
        p, q = plate.get_world_pose()
        r = Rotation.from_quat(q[[1, 2, 3, 0]]).as_euler("xyz", degrees=True)
        cx, cy = xy.get_joint_positions()[si] * 1000
        return np.r_[p * 1000 - [cx, cy - 32, 0], r, cx, cy]

    def step(a):
        xy.apply_action(
            ArticulationAction(joint_indices=ids, joint_positions=np.deg2rad(a))
        )
        world.step(render=False)

    pairs = set()

    def contacts(headers, data):
        for h in headers:
            if h.num_contact_data and any(
                np.linalg.norm(data[j].impulse) > 1e-9
                for j in range(
                    h.contact_data_offset, h.contact_data_offset + h.num_contact_data
                )
            ):
                paths = [
                    str(PhysicsSchemaTools.intToSdfPath(x))
                    for x in (h.collider0, h.collider1)
                ]
                if any("/Plate/" in p for p in paths):
                    pairs.update(p for p in paths if "/Plate/" not in p)

    sub = get_physx_simulation_interface().subscribe_contact_report_events(contacts)

    def valid(a):
        return bool(
            abs(a[2] - 286.6) < 0.2
            and max(abs(a[:2])) < 1
            and max(abs(a[3:5])) < 0.3
            and abs(a[5]) < 0.8
        )

    def release(x, y, angle, z):
        plate.set_world_pose(
            position=np.array([x, y - 32, z]) / 1000,
            orientation=np.array(
                [
                    math.cos(math.radians(angle / 2)),
                    0,
                    0,
                    math.sin(math.radians(angle / 2)),
                ]
            ),
        )
        plate.set_linear_velocity(np.zeros(3))
        plate.set_angular_velocity(np.zeros(3))
        pairs.clear()

    trials = []
    motion = []
    tests = (
        [(0, 0, 0)]
        if old
        else [
            (0, 0, 0),
            (0.4, 0, 0),
            (-0.4, 0, 0),
            (0, 0.4, 0),
            (0, -0.4, 0),
            (0, 0, 0.25),
            (0, 0, -0.25),
            (0.3, 0.3, 0.2),
            (-0.3, -0.3, -0.2),
            (0, 0, 0),
        ]
    )
    if movie:
        import omni.usd, shutil, subprocess
        from pxr import UsdGeom

        tests = [(3, 0, 0), (0, 0, 0)]
        item = UsdGeom.Imageable(
            omni.usd.get_context().get_stage().GetPrimAtPath("/World/Plate")
        )
        item.MakeInvisible()
        shot("empty")
        item.MakeVisible()
        ff = shutil.which("ffmpeg") or str(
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
                "1080x810",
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
                "seating.mp4",
            ],
            stdin=subprocess.PIPE,
        )

        def record(count=1):
            world.render()
            pipe.stdin.write(rgb.get_data()[:, :, :3].tobytes() * count)

        from PIL import Image

        pipe.stdin.write(Image.open("control_empty.png").convert("RGB").tobytes() * 28)
    for j, off in enumerate(tests):
        release(*off, 315 if old or movie else 297)
        if j == 0:
            shot("start")
        if movie and j == 1:
            shot("above")
            record(14)
        for i in range(300):
            step([0, 0])
            if movie and j == 1 and i < 42:
                record()
            if i == 215:
                pairs.clear()
        a = measure()
        trials.append(
            dict(
                offset=off,
                pose=a.tolist(),
                supports=sorted(pairs),
                seated=valid(a) and any("Shelf" in p for p in pairs),
            )
        )
        print(
            "DROP", off, a.round(4), trials[-1]["seated"], list(pairs)[:3], flush=True
        )
        if j == 0:
            shot("rest")
        if movie and j == 1:
            shot("seated")
            record(12)
    if not old:
        last = np.zeros(2)
        for k, target in enumerate(
            [[150, 0], [-150, 0], [0, 150], [0, -150], [150, 150], [-150, -150], [0, 0]]
        ):
            target = np.array(target)
            for i in range(420):
                t = min(1.0, (i + 1) / 350)
                step(last + (target - last) * t * t * (3 - 2 * t))
                motion.append(measure())
                if movie and i % 12 == 0:
                    record()
            print("MOVE", target, measure().round(4), flush=True)
            last = target
            if k in (0, 3, 6):
                shot("move" + str(k))
    if movie:
        pipe.stdin.close()
        assert pipe.wait() == 0
    info = dict(
        model=tag,
        columns="x_rel_mm y_rel_mm z_mm roll_deg pitch_deg yaw_deg stage_x_mm stage_y_mm",
        trials=trials,
    )
    if motion:
        a = np.array(motion)
        np.savetxt("movement.csv", a, delimiter=",", header=info["columns"])
        info.update(
            peak_relative_mm=np.abs(a[:, :2]).max(0).tolist(),
            z_limits_mm=[float(a[:, 2].min()), float(a[:, 2].max())],
            retained=all(valid(t) for t in a),
            travel_mm=np.ptp(a[:, 6:], axis=0).tolist(),
        )
    Path(tag + ".json").write_text(json.dumps(info, indent=2))
    print("DONE", flush=True)
except Exception:
    traceback.print_exc()
    raise
finally:
    app.close()
