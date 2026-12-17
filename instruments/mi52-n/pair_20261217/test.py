from pathlib import Path
import os, sys, json, traceback

os.chdir(Path(__file__).resolve().parent)
n = int(sys.argv.pop(1))
from isaacsim import SimulationApp

app = SimulationApp(dict(headless=True, multi_gpu=False, width=1080, height=900))
try:
    import numpy as np
    from PIL import Image
    from isaacsim.core.utils.stage import open_stage, is_stage_loading
    from isaacsim.core.api import World
    from isaacsim.core.api.objects import DynamicSphere
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from omni.physx import get_physx_scene_query_interface
    import omni.replicator.core as rep
    from pxr import PhysxSchema

    assert open_stage(str(Path(f"test{n}.usda").resolve()))
    while is_stage_loading():
        app.update()
    world = World(physics_dt=1 / 240, rendering_dt=1 / 60, stage_units_in_meters=1)
    if n == 1:
        arm = world.scene.add(
            SingleArticulation("/World/Device/Links/chassis", name="balance")
        )
    world.reset()
    out = {"model": n, "hz": 240}

    def save():
        Path(f"result{n}.json").write_text(json.dumps(out, indent=2))
        print("RESULT", out, flush=True)

    product = rep.create.render_product("/World/Overview", (1080, 900))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach([product])

    def shot(name):
        for _ in range(32):
            world.render()
        for _ in range(100):
            frame = rgb.get_data()
            if (
                frame.ndim == 3
                and frame.shape[:2] == (900, 1080)
                and frame.dtype == np.uint8
            ):
                Image.fromarray(frame).save(f"{n}_{name}.png")
                return
            world.render()
        raise RuntimeError("No RGB frame")

    def step():
        world.step(render=False)

    if n == 1:
        print("DOFs", arm.dof_names, flush=True)
        start = arm.get_world_pose()[0].copy()
        rest = []
        for i in range(300):
            step()
            rest.append(np.r_[arm.get_world_pose()[0], arm.get_joint_positions()])
        out["rest_range_mm"] = (np.ptp(rest, axis=0) * 1000).tolist()
        out["dofs"] = arm.dof_names
        save()
        shot("closed")
        ctrl = arm.get_articulation_controller()
        ctrl.set_gains(kps=np.full(3, 8000.0), kds=np.full(3, 110.0))
        out["test_gains"] = [8000, 110]
        limit = np.array([0.134 if "top" in name else 0.138 for name in arm.dof_names])

        def sweep(opening):
            history = []
            for i in range(600):
                a = min(1, i / 420)
                a = a * a * (3 - 2 * a)
                arm.apply_action(
                    ArticulationAction(
                        joint_positions=limit * (a if opening else 1 - a)
                    )
                )
                step()
                history.append(arm.get_joint_positions().copy())
            history = np.array(history)
            return dict(
                end_mm=(history[-1] * 1000).tolist(),
                min_mm=(history.min(0) * 1000).tolist(),
                max_mm=(history.max(0) * 1000).tolist(),
                base_shift_mm=float(
                    np.linalg.norm(arm.get_world_pose()[0] - start) * 1000
                ),
            )

        out["open"] = sweep(True)
        save()
        shot("open")
        out["close"] = sweep(False)
        save()
    else:
        for i in range(300):
            step()
        shot("stage")
    points = (
        [(0, 0.049, 0.17)]
        if n == 1
        else [
            (-0.095, -0.11, 0.34),
            (0.095, -0.11, 0.34),
            (-0.095, -0.06, 0.34),
            (0.095, -0.06, 0.34),
        ]
    )
    probes = []
    for x, y, z in points:
        hit = get_physx_scene_query_interface().raycast_closest(
            (x, y, z), (0.0, 0.0, -1.0), 0.18
        )
        print("RAY", hit, flush=True)
        probes.append(
            dict(
                origin=[x, y, z],
                surface=hit.get("collision", ""),
                height=float(hit["position"][2]) if hit["hit"] else None,
            )
        )
    world.stop()
    balls = []
    for i, pt in enumerate(points):
        p = world.scene.add(
            DynamicSphere(
                prim_path=f"/World/Probe{i}",
                name=f"p{i}",
                position=np.array(pt),
                radius=0.005,
                mass=0.002,
                color=np.array([0.92, 0.16, 0.02]),
            )
        )
        api = PhysxSchema.PhysxCollisionAPI.Apply(p.prim)
        api.CreateRestOffsetAttr(0.0)
        api.CreateContactOffsetAttr(0.0005)
        balls.append(p)
    world.reset()
    trace = []
    for i in range(300):
        step()
        trace.append([p.get_world_pose()[0].copy() for p in balls])
    for i, r in enumerate(probes):
        a = np.array(trace)[:, i, :]
        r["end"] = a[-1].tolist()
        r["tail_z_range_mm"] = float(np.ptp(a[-60:, 2]) * 1000)
        r["pass"] = bool(
            r["height"]
            and ("weighing_pan" if n == 1 else "/Stage/") in r["surface"]
            and abs(a[-1, 2] - r["height"] - 0.005) < 0.001
            and r["tail_z_range_mm"] < 0.1
        )
    out["drops"] = probes
    save()
    shot("drop")
except Exception:
    traceback.print_exc()
    raise
finally:
    app.close()
