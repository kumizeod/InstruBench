"""Run with Isaac Sim 5.1 python.sh or python.bat in a fresh package."""

import argparse, json, csv, time
from pathlib import Path
import numpy as np

p = argparse.ArgumentParser()
p.add_argument("--camera")
p.add_argument("--gui", action="store_true")
p.add_argument("--frames", type=int, default=0)
a, _ = p.parse_known_args()
base = Path(__file__).resolve().parent
job = json.loads((base / "job.json").read_text(encoding="utf8"))
robot = job.get("robot")
from isaacsim import SimulationApp

app = SimulationApp({"headless": not a.gui, "renderer": "RaytracedLighting"})
try:
    import omni.kit.commands, omni.usd
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.stage import open_stage, is_stage_loading
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from pxr import UsdGeom, Gf, UsdPhysics, Usd
    from PIL import Image

    enable_extension("isaacsim.sensors.camera")
    from isaacsim.sensors.camera import Camera

    def settle():
        app.update()
        deadline = time.time() + 240
        while is_stage_loading():
            if time.time() > deadline:
                raise TimeoutError("stage")
            app.update()

    if robot and robot["asset"].endswith(".urdf"):
        enable_extension("isaacsim.asset.importer.urdf")
        settle()
        ok, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
        if not ok:
            raise RuntimeError("URDF extension unavailable")
        cfg.set_fix_base(True)
        cfg.set_merge_fixed_joints(False)
        dest = base / "converted" / "arm.usd"
        dest.parent.mkdir(exist_ok=True)
        ok, _ = omni.kit.commands.execute(
            "URDFParseAndImportFile",
            urdf_path=str(base / robot["asset"]),
            import_config=cfg,
            dest_path=str(dest),
        )
        settle()
        if not ok or not dest.exists():
            raise RuntimeError("URDF conversion failed")
    open_stage(str(base / "lab.usda"))
    settle()
    s = omni.usd.get_context().get_stage()
    if robot and robot["asset"].endswith(".urdf"):
        parent = UsdGeom.Xform.Define(s, "/World/Arm")
        parent.AddTranslateOp().Set(Gf.Vec3d(*robot.get("xyz", [0, 0, 0])))
        parent.AddRotateXYZOp().Set(
            Gf.Vec3f(*map(float, np.degrees(robot.get("rpy", [0, 0, 0]))))
        )
        s.DefinePrim("/World/Arm/Robot").GetReferences().AddReference(
            "./converted/arm.usd"
        )
        settle()
    s.GetRootLayer().Export(str(base / "assembled.usda"))
    world = World(stage_units_in_meters=1.0, physics_prim_path="/World/Physics")
    arm = None
    if robot:
        roots = [
            str(x.GetPath())
            for x in s.Traverse()
            if str(x.GetPath()).startswith("/World/Arm/")
            and x.HasAPI(UsdPhysics.ArticulationRootAPI)
        ]
        if len(roots) != 1:
            raise ValueError(("Expected one articulation root", roots))
        arm = world.scene.add(SingleArticulation(prim_path=roots[0], name="arm"))
    camera = a.camera or job["cameras"][0]
    if camera not in job["cameras"]:
        raise ValueError(camera)
    cam = Camera(prim_path="/World/" + camera, resolution=tuple(job["resolution"]))
    world.reset()
    cam.initialize()
    for _ in range(12):
        world.render()
    frames = base / ("render_" + camera)
    frames.mkdir(exist_ok=False)
    log = dict(
        camera=camera, dofs=list(arm.dof_names) if arm is not None else [], frames=0
    )
    samples = [None]
    if robot and robot.get("trajectory"):
        with (base / robot["trajectory"]).open(encoding="utf-8-sig") as f:
            reader = csv.reader(f)
            keys = next(reader)[1:]
            rows = np.array(list(reader), float)
        indices = np.array([log["dofs"].index(k) for k in keys], dtype=np.int32)
        times = rows[:, 0] - rows[0, 0]
        ts = np.arange(int(np.floor(times[-1] * job["fps"])) + 1) / job["fps"]
        samples = np.stack([np.interp(ts, times, col) for col in rows[:, 1:].T], axis=1)
    for i, q in enumerate(samples):
        if a.frames and i >= a.frames:
            break
        if q is not None:
            arm.set_joint_positions(q, joint_indices=indices)
            if not np.allclose(
                arm.get_joint_positions(joint_indices=indices), q, atol=0.001
            ):
                raise RuntimeError("Joint state mismatch")
        for _ in range(3):
            world.render()
        rgba = np.asarray(cam.get_rgba())
        if rgba.size == 0 or not rgba[:, :, :3].any():
            raise RuntimeError("No camera image")
        Image.fromarray(rgba[:, :, :3].astype(np.uint8)).save(frames / f"{i:06}.png")
        log["frames"] += 1
    (frames / "run.json").write_text(json.dumps(log, indent=2))
    if a.gui:
        while app.is_running():
            app.update()
finally:
    app.close()
