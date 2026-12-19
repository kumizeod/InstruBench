"""One fresh, non-persistent stage per trial."""

import json, math
import omni.usd
from pxr import UsdPhysics as P, PhysxSchema as X
from isaacsim.core.api import World
from isaacsim.core.prims import RigidPrim, SingleArticulation
from isaacsim.core.utils.types import ArticulationAction
from .trial import Rules, Trial
from .controller import program
from .scene51 import build
from .contacts51 import Contacts, FORBIDDEN, pair
from .t03 import Judge, pose


def episode(
    app, c, key, folder, mode="normal", gui=False, disturbance=None, bench=False
):
    _, design, condition, case = key
    ctx = omni.usd.get_context()
    ctx.new_stage()
    s = ctx.get_stage()
    checkpoints = {}
    observed = {}
    bare = bench and design == "bare"
    forbidden = FORBIDDEN
    judge_type = Judge
    if bench:
        from . import cell51, domains

        if c.get("level") == 3:
            from .controller import pose as home_pose

            home = home_pose(
                c["pickup"][0], c["pickup"][2] + c["approach_clearance"], c["open"]
            )
            plan = None
        else:
            home, plan = domains.trajectory(c, disturbance, checkpoints, bare)
        base, tubes = cell51.build(s, c, design, home)
        forbidden = cell51.forbidden(bare)
        judge_type = cell51.Judge
    else:
        home, plan = program(c, mode, disturbance, checkpoints)
        base, tubes = build(
            s,
            c,
            design,
            c.get("layout", "both") if c.get("level") else condition,
            int(case.split("-")[0]),
            home,
        )
    while ctx.get_stage_loading_status()[2]:
        app.update()
    hz = c["hz"]
    stride = hz // c["control_hz"]
    w = World(physics_dt=1 / hz, rendering_dt=1 / 60, stage_units_in_meters=1)
    arm = w.scene.add(SingleArticulation("/World/SR5", name="arm"))
    paths = dict(gripper=base, Tool="/World/Tool", **{n: "/World/" + n for n in tubes})
    if bare:
        paths.pop("Tool")
    views = {k: w.scene.add(RigidPrim(p, name=k)) for k, p in paths.items()}
    sensor = Contacts(1 / hz, c["witness_n"])
    tag = "-".join(key)
    try:
        w.reset()
        if gui:
            from isaacsim.core.utils.viewports import set_camera_view

            set_camera_view(eye=[0.72, -1.15, 0.84], target=[0.45, 0, 0.33])
        if arm.dof_names != ["joint" + str(i) for i in range(1, 7)] + [
            "rg75_gripper_joint",
            "rg75_right_finger_joint",
        ]:
            raise RuntimeError(arm.dof_names)
        for i in range(c["warmup_steps"]):
            sensor.reset()
            w.step(render=False)
        for p in s.Traverse():
            if p.HasAPI(P.RigidBodyAPI) and not p.HasAPI(X.PhysxContactReportAPI):
                raise RuntimeError(str(p.GetPath()))
        f = sensor.sample()
        if (not bare and not f.get(pair("Tool", "stand"))) or (
            not bench and not all(f.get(pair(k, "guide")) for k in tubes)
        ):
            raise RuntimeError(f"initial support verification failed: {f}")
        judge = judge_type(c, tubes, views)
        dt = w.get_physics_dt()
        start = w.current_time_step_index
        clock = w.current_time
        if not math.isclose(dt, 1 / hz, rel_tol=1e-6):
            raise RuntimeError(dt)
        trial = Trial(
            Rules(**c["timing"], max_jump_m=c["max_jump_m"]),
            dt,
            pose(views["gripper"])[0],
            forbidden,
        )
        init = dict(
            key=key,
            mode=mode,
            base=base,
            joints=arm.get_joint_positions().tolist(),
            poses={
                k: [p.tolist(), q.as_quat().tolist()]
                for k, v in views.items()
                for p, q in [pose(v)]
            },
            contacts=dict(f),
            origin=judge.origin.tolist(),
            axis=judge.axis.tolist(),
        )
        (folder / "trajectories" / f"{tag}.initial.json").write_text(
            json.dumps(init, indent=2)
        )
        if plan is None:
            from .agent import Observation, bounded_action
            from .levels import load
            import numpy as np

            policy = load(c["agent"])
            policy.reset()
            limits = list(zip(arm.dof_properties["lower"], arm.dof_properties["upper"]))
        reason = None
        gripped_at = None
        clear_at = None
        with (folder / "trajectories" / f"{tag}.jsonl").open("x") as file:
            while trial.result is None:
                i = trial.steps
                if i % stride == 0:
                    try:
                        if plan is None:
                            obs = Observation(
                                c["cell"]["label"],
                                tuple(arm.get_joint_positions().tolist()),
                            )
                            command = np.array(
                                bounded_action(policy, obs, limits).joint_targets
                            )
                        else:
                            command = plan[min(len(plan) - 1, i // stride)]
                        arm.apply_action(ArticulationAction(joint_positions=command))
                    except (Exception, KeyboardInterrupt) as error:
                        # Only the command failed. All elapsed steps have full telemetry.
                        if not i:
                            raise
                        reason = f"command failed: {type(error).__name__}: {error}"
                        trial.finish(
                            "abort" if isinstance(error, KeyboardInterrupt) else "crash"
                        )
                        break
                sensor.reset()
                w.step(render=False)
                if gui and i % (hz // 60) == 0:
                    w.render()
                if (
                    w.current_time_step_index != start + i + 1
                    or w.get_physics_dt() != dt
                    or not math.isclose(
                        w.current_time - clock,
                        (i + 1) * dt,
                        abs_tol=c["max_clock_error_s"],
                    )
                ):
                    raise RuntimeError("invalid simulation time or physics step")
                if mode == "sensor" and i == 5:
                    sensor.reset()
                f = sensor.sample()
                gp, signals, detail = judge.read(f)
                if not bare and i + 1 in checkpoints:
                    from scipy.spatial.transform import Rotation

                    name, target = checkpoints[i + 1]
                    rot = (
                        Rotation.from_quat(detail["gripper_q"])
                        * Rotation.from_quat([0, 1, 0, 0]).inv()
                    )
                    observed[name] = dict(
                        step=i + 1,
                        reference_error_m=(gp - target).tolist(),
                        rotation_error_rad=rot.as_rotvec().tolist(),
                        tool_m=detail["tool"],
                        tool_q=detail["tool_q"],
                    )
                if detail.get("slip") is not None and "initial_offset" not in observed:
                    observed["initial_offset"] = dict(step=i + 1, **detail["offset"])
                before = len(trial.events)
                trial.step(gp, {k: f.get(k, 0.0) for k in forbidden}, **signals)
                for e in trial.events[before:]:
                    e["colliders"] = sensor.paths[e["pair"]]
                if trial.grip and gripped_at is None:
                    gripped_at = i + 1
                if judge.clear and clear_at is None:
                    clear_at = i + 1
                if trial.violation and not reason:
                    reason = (
                        "wrong tube"
                        if judge.wrong
                        else "tube lost"
                        if judge.lost
                        else "grip lost"
                    )
                file.write(
                    json.dumps(
                        dict(
                            step=i + 1,
                            time_s=(i + 1) * dt,
                            reference=gp.tolist(),
                            joint_target=command.tolist(),
                            joints=arm.get_joint_positions().tolist(),
                            forces=dict(f),
                            **signals,
                            **detail,
                        ),
                        allow_nan=False,
                    )
                    + "\n"
                )
                if bare and (trial.events or judge.clear):
                    trial.finish("abort")
                if mode == "miss" and i >= hz * 1.5:
                    trial.finish("abort")
                if mode == "drop" and trial.violation and i >= hz * 2:
                    trial.finish("abort")
        r = trial.result
        if not reason and not r.success:
            reason = (
                "forbidden collision"
                if r.collision
                else "no grasp"
                if not r.grip
                else "goal not held"
            )
        if bare:
            reason = (
                "target reached"
                if judge.peak >= c["cell"]["goal"]
                else "guard contact"
                if trial.events
                else "no actuation"
            )
        return r, dict(
            key=key,
            mode=mode,
            forbidden=forbidden,
            planned=disturbance,
            measured=observed,
            dt=dt,
            steps=trial.steps,
            grip_step=gripped_at,
            clear_step=clear_at,
            peak=float(judge.peak) if bench else None,
            touched=bool(judge.touched),
            reason=reason,
            events=trial.events,
        )
    finally:
        sensor.sub = None
        w.stop()
        w.clear_all_callbacks()
        World.clear_instance()
