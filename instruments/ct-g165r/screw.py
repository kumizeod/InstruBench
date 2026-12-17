from pathlib import Path
import json, os, sys, traceback

os.chdir(Path(__file__).resolve().parent)
from isaacsim import SimulationApp

gui = "--gui" in sys.argv
full = "--full" in sys.argv
movie = "--movie" in sys.argv
tag = "rack" if full else "one"
app = SimulationApp(dict(headless=not gui, multi_gpu=False, width=960, height=720))
try:
    import numpy as np
    import omni.usd
    from isaacsim.core.utils.stage import open_stage, is_stage_loading
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation, RigidPrim
    from isaacsim.core.utils.types import ArticulationAction
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools

    assert open_stage(str(Path("FinalFull.usda" if full else "Final.usda").resolve()))
    while is_stage_loading():
        app.update()
    w = World(physics_dt=1 / 480, rendering_dt=1 / 60, stage_units_in_meters=1)
    arm = w.scene.add(SingleArticulation("/World/RotorLid", name="lid"))
    tubes = w.scene.add(RigidPrim("/World/Tube.*", name="tubes"))
    body = w.scene.add(RigidPrim("/World/Door", name="door"))
    contacts = {}
    seen = set()

    def report(headers, data):
        for h in headers:
            if not h.num_contact_data:
                continue
            paths = [
                str(PhysicsSchemaTools.intToSdfPath(x))
                for x in [h.collider0, h.collider1]
            ]
            if any("/Door" in p for p in paths):
                if tuple(paths) not in seen:
                    print(
                        "HIT", paths, data[h.contact_data_offset].separation, flush=True
                    )
                    seen.add(tuple(paths))
                continue
            for p in paths:
                if "RotorLid" not in p:
                    v = contacts.setdefault(p, [0, 0.0])
                    v[0] += 1
                    v[1] = min(v[1], 1000 * data[h.contact_data_offset].separation)

    sub = get_physx_simulation_interface().subscribe_contact_report_events(report)
    w.reset()
    from mechanism import Door, support

    stage = omni.usd.get_context().get_stage()
    door = Door(stage, body)
    w.add_physics_callback("assist", door.step)

    def cycle():
        import door_test

        door_test.run(w, door, movie)

    print("JOINTS", arm.dof_names, arm.get_joint_positions(), flush=True)
    turn = arm.dof_names.index("Turn")
    lift = arm.dof_names.index("Lift")
    tubes0 = tubes.get_world_poses()[0].copy()

    def command(rev):
        arm.apply_action(
            ArticulationAction(
                joint_indices=np.array([turn]),
                joint_positions=np.array([rev * 2 * np.pi]),
            )
        )

    def read():
        q = arm.get_joint_positions()
        return float(q[turn] / (2 * np.pi)), float(q[lift] * 1000)

    def test():
        rows = []
        states = []
        prev = 0
        for target in [0, 1.0, 2.0, 3.0, 3.5, 0]:
            length = max(200, int(480 * abs(target - prev)))
            for i in range(length + 180):
                t = min(1, (i + 1) / length)
                cmd = prev + (target - prev) * t * t * (3 - 2 * t)
                command(cmd)
                w.step(render=False)
                rows.append([cmd, *read()])
            prev = target
            state = [target, *read()]
            states.append(state)
            print("POSE", state, flush=True)
        rows = np.array(rows)
        err = float(np.abs(rows[:, 2] - rows[:, 1] * 2).max())
        drift = np.linalg.norm(tubes.get_world_poses()[0] - tubes0, axis=1) * 1000
        ok = (
            err < 0.05
            and all(abs(x - y) < 0.005 and abs(2 * x - z) < 0.05 for x, y, z in states)
            and len(drift) == (12 if full else 1)
            and max(drift) < 1
            and not any("/Tube" in k for k in contacts)
        )
        result = dict(
            passed=bool(ok),
            pitch_mm=2,
            turns=3.5,
            contact_pairs=contacts,
            max_lead_error_mm=err,
            states=states,
            tube_drift_mm=drift.tolist(),
        )
        Path(tag + "_screw.json").write_text(json.dumps(result, indent=2))
        np.savetxt(
            tag + "_screw.csv",
            rows,
            header="target_turns,actual_turns,lift_mm",
            delimiter=",",
        )
        print("FINAL", result, flush=True)
        assert ok

    if not gui:
        cycle()
        assert not seen, seen
        if "--door" not in sys.argv:
            door.release()
            for i in range(1400):
                if i == 350:
                    door.nudge()
                w.step(render=False)
            assert door.state == "Open"
            support(stage, door.angle)
        if "--door" not in sys.argv:
            test()
    else:
        import omni.ui as ui
        from omni.kit.viewport.utility import get_active_viewport

        def camera(name):
            get_active_viewport().camera_path = "/World/" + name

        from omni.kit.viewport.utility import get_active_viewport_and_window
        from omni.ui_scene import scene as sc

        vp, window = get_active_viewport_and_window()
        camera("Front")

        def unlock(*args):
            print("TOUCH Door key", flush=True)
            door.release()

        key = (0.0127, -0.3453, 0.17765)
        edge = (0, -0.264, 0.275)
        with window.get_frame("CT-G165R"):
            view = sc.SceneView(
                aspect_ratio_policy=sc.AspectRatioPolicy.PRESERVE_ASPECT_FIT
            )
            with view.scene:
                with sc.Transform(transform=sc.Matrix44.get_translation_matrix(*key)):
                    with sc.Transform(
                        transform=sc.Matrix44.get_rotation_matrix(50, 0, 0, True)
                    ):
                        hit = sc.Rectangle(
                            0.021,
                            0.010,
                            wireframe=False,
                            color=[0.15, 0.9, 1.0, 0.10],
                            gesture=sc.ClickGesture(on_ended_fn=unlock),
                        )
                with sc.Transform(transform=sc.Matrix44.get_translation_matrix(*edge)):
                    with sc.Transform(
                        transform=sc.Matrix44.get_rotation_matrix(70, 0, 0, True)
                    ):
                        lift_area = sc.Rectangle(
                            0.29,
                            0.035,
                            wireframe=False,
                            color=[0.1, 0.8, 1.0, 0.10],
                            gesture=sc.ClickGesture(on_ended_fn=door.nudge),
                        )
        vp.add_scene_view(view)
        panel = ui.Window(
            "CT-G165R", width=315, height=242, position_x=10, position_y=85
        )
        target = ui.SimpleFloatModel(0.0)
        with panel.frame:
            with ui.VStack(spacing=4):
                status = ui.Label("Locked")
                with ui.HStack():
                    for name in ["Front", "Touch", "Side", "Detail"]:
                        ui.Button(name, clicked_fn=lambda n=name: camera(n))
                ui.Label("Touch bottom key 4, then tap the lid edge")
                with ui.HStack():
                    ui.Button("Unlock", clicked_fn=unlock)
                    ui.Button("Lift +1.5 N", clicked_fn=door.nudge)
                    ui.Button("Close", clicked_fn=door.close)
                with ui.VStack(spacing=4) as rotor:
                    ui.Label("Rotor lid  /  CCW turns")
                    ui.FloatSlider(model=target, min=0.0, max=3.5, step=0.01)
                    with ui.HStack():
                        ui.Button(
                            "Tighten CW", clicked_fn=lambda: target.set_value(0.0)
                        )
                        ui.Button(
                            "Loosen CCW", clicked_fn=lambda: target.set_value(3.5)
                        )
                    label = ui.Label("Reading joints...")
        frame = 0
        cmd = 0.0
        smoke = "--smoke" in sys.argv
        if smoke:
            import carb.input, omni.appwindow
            from pxr import Gf

            def press(point, step):
                ndc = vp.world_to_ndc.Transform(Gf.Vec3d(*point))
                x, y = view.screen_position_x, view.screen_position_y
                width, height = view.computed_width, view.computed_height
                ratio = vp.resolution[0] / vp.resolution[1]
                px = x + width / 2 + ndc[0] * min(width, height * ratio) / 2
                py = y + height / 2 - ndc[1] * min(height, width / ratio) / 2
                if step == 0:
                    print(
                        "TEST PICK",
                        px,
                        py,
                        x,
                        y,
                        width,
                        height,
                        vp.resolution,
                        flush=True,
                    )
                events = carb.input.MouseEventType
                mouse = omni.appwindow.get_default_app_window().get_mouse()
                scale = ui.Workspace.get_dpi_scale()
                carb.input.acquire_input_provider().buffer_mouse_event(
                    mouse,
                    [events.MOVE, events.LEFT_BUTTON_DOWN, events.LEFT_BUTTON_UP][step],
                    (
                        px * scale / ui.Workspace.get_main_window_width(),
                        py * scale / ui.Workspace.get_main_window_height(),
                    ),
                    0,
                    (px * scale, py * scale),
                )

        while app.is_running():
            if w.is_playing():
                hit.visible = door.state == "Locked"
                lift_area.visible = door.state == "Released"
                rotor.enabled = door.state == "Open"
                if smoke:
                    if frame in (30, 31, 32):
                        press(key, frame - 30)
                    if frame in (110, 111, 112):
                        press(edge, frame - 110)
                    if frame in [100, 260]:
                        print("GUI TEST", frame, door.state, door.angle, flush=True)
                        assert door.state == ("Released" if frame == 100 else "Open")
                        if frame == 260:
                            break
                if door.state == "Open":
                    cmd += float(np.clip(target.as_float - cmd, -1 / 60, 1 / 60))
                command(cmd)
                support(stage, door.angle)
                w.step(render=True)
                rev, mm = read()
                status.text = f"{door.state}   |   {door.angle:.2f} deg"
                label.text = f"{rev:.4f} turns   |   Lift {mm:.4f} mm"
                frame += 1
            else:
                app.update()
        vp.remove_scene_view(view)
finally:
    app.close()
