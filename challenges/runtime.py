"""One independent Isaac Sim stage per evaluation."""

import json, math
import numpy as np
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import RigidPrim, SingleArticulation
from isaacsim.core.utils.types import ArticulationAction
from tool_eval.cell51 import build, pose
from tool_eval.contacts51 import Contacts
from tool_eval.agent import bounded_action
from tool_eval.levels import load
from .protocol import reference, TASKS, Judge, HZ, RATE, TIMEOUT, progress


def run(app, c, factory, noise, log, gui):
    ctx = omni.usd.get_context()
    ctx.new_stage()
    task = c["name"]
    home = reference(task, 0)
    base, _ = build(ctx.get_stage(), c, "bare", home)
    while ctx.get_stage_loading_status()[2]:
        app.update()
    w = World(physics_dt=1 / HZ, rendering_dt=1 / 60, stage_units_in_meters=1)
    sensor = camera = None
    try:
        arm = w.scene.add(SingleArticulation("/World/SR5", name="arm"))
        grip = w.scene.add(RigidPrim(base, name="gripper"))
        target = w.scene.add(RigidPrim("/World/Target", name="target"))
        sensor = Contacts(1 / HZ, c["witness_n"])
        if factory:
            from .vision import RGBD

            camera = RGBD(ctx.get_stage())
        w.reset()
        if gui:
            from isaacsim.core.utils.viewports import set_camera_view

            set_camera_view(eye=[0.84, -0.8, 0.73], target=[0.4, 0, 0.28])
        if arm.dof_names != [f"joint{i}" for i in range(1, 7)] + [
            "rg75_gripper_joint",
            "rg75_right_finger_joint",
        ]:
            raise RuntimeError("unexpected arm")
        for _ in range(c["warmup_steps"]):
            sensor.reset()
            w.step(render=False)
        sensor.sample()
        origin = np.array([0.48, 0, 0.24 - c["depth"]])
        start = pose(target)[0]
        if (
            abs(start[2] - origin[2]) > 0.001
            or np.linalg.norm(start[:2] - origin[:2]) > 0.003
        ):
            raise RuntimeError(f"unstable initial state {task}: {start - origin}")
        judge = Judge(task)
        prev = pose(grip)[0]
        distance = 0.0
        status = "timeout"
        ticks = 0
        error = None
        if factory:
            limits = tuple(
                zip(arm.dof_properties["lower"], arm.dof_properties["upper"])
            )
            try:
                agent = load(factory)
                agent.reset()
            except Exception as e:
                status = "crash"
                error = str(e)
        for tick in range(TIMEOUT * RATE):
            if error is not None:
                break
            if factory:
                obs = camera.observe(w, TASKS[task].instruction, arm)
                try:
                    command = np.array(bounded_action(agent, obs, limits))
                except Exception as e:
                    status = "crash"
                    error = str(e)
                    break
            else:
                command = reference(task, (tick + 1) / RATE, noise)
            arm.apply_action(ArticulationAction(joint_positions=command))
            peak = {}
            for _ in range(HZ // RATE):
                sensor.reset()
                w.step(render=False)
                ticks += 1
                f = sensor.sample()
                judge.sample(f)
                for k, v in f.items():
                    peak[k] = max(peak.get(k, 0), v)
                gp = pose(grip)[0]
                distance += math.dist(gp, prev)
                prev = gp
                if judge.collision:
                    break
            if gui:
                w.render()
            xyz, rot = pose(target)
            v = target.get_velocities()[0]
            speed = float(np.linalg.norm(v[:3]))
            spin = float(np.linalg.norm(v[3:]))
            value = progress(task, xyz - origin, rot.as_matrix())
            clear = not any(
                f.get(k, 0) > 0
                for k in ("Housing|Target", "Floor|Target", "Table|Target")
            )
            on_shelf = bool(
                f.get("Floor|Target", 0) > 0
                and abs(xyz[1]) <= 0.020
                and 0.633 <= xyz[0] <= 0.682
                and abs(xyz[2] - 0.21205) < 0.0005
            )
            success = judge.tick(value, speed, spin, clear, on_shelf=on_shelf)
            log.write(
                json.dumps(
                    dict(
                        step=ticks,
                        command=command.tolist(),
                        joints=arm.get_joint_positions().tolist(),
                        tcp=gp.tolist(),
                        xyz=xyz.tolist(),
                        xyzw=rot.as_quat().tolist(),
                        progress=value,
                        speed=speed,
                        spin=spin,
                        hold=judge.hold,
                        forces=peak,
                        grip=judge.grip,
                        collision=judge.collision,
                    ),
                    allow_nan=False,
                )
                + "\n"
            )
            if judge.collision or success:
                status = "collision" if judge.collision else "ok"
                break
        return dict(
            status=status,
            success=status == "ok",
            grip=judge.grip,
            collision=judge.collision,
            touched=judge.touched,
            time_s=ticks / HZ,
            path_m=distance,
            error=error,
        )
    finally:
        if camera is not None:
            camera.close()
        if sensor is not None:
            sensor.sub = None
        w.stop()
        w.clear_all_callbacks()
        World.clear_instance()
