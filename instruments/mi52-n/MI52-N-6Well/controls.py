def interact(app, world, apply, state, smoke=False):
    import numpy as np
    import omni.ui as ui
    import omni.appwindow
    import carb.input
    from pxr import Gf
    from omni.kit.viewport.utility import get_active_viewport_and_window

    vp, window = get_active_viewport_and_window()
    vp.camera_path = "/World/Controls"
    inp = carb.input.acquire_input_interface()
    mouse = omni.appwindow.get_default_app_window().get_mouse()
    overlay = window.get_frame("mi52-xy-knobs")
    sliders = [ui.SimpleFloatModel(0.0), ui.SimpleFloatModel(0.0)]
    drag = []

    def begin(index, button):
        if button == 0:
            drag[:] = [
                index,
                inp.get_mouse_coords_pixel(mouse)[0],
                sliders[index].as_float,
            ]

    def reset():
        for m in sliders:
            m.set_value(0.0)

    def drag_to(x):
        i, start, ang = drag
        sliders[i].set_value(float(np.clip(ang + (x - start) * 1.5, -150, 150)))

    knobs = []
    with overlay:
        with ui.ZStack():
            for i in (0, 1):
                with ui.Placer(offset_x=0, offset_y=0, width=24, height=24) as pl:
                    rect = ui.Rectangle(
                        width=24,
                        height=24,
                        style={"background_color": 0x00000000, "border_radius": 3},
                        tooltip=("Lower knob: X", "Upper knob: Y")[i],
                    )
                    rect.set_mouse_pressed_fn(lambda x, y, b, m, j=i: begin(j, b))
                knobs.append((pl, rect))
    panel = ui.Window(
        "MI52-N   |   XY", width=300, height=245, position_x=35, position_y=110
    )
    with panel.frame:
        with ui.VStack(spacing=5, height=0):
            ui.Label("  Drag either knob horizontally or use the sliders")
            for i, title in [
                (1, "  Upper knob   /   Y    Front - Back"),
                (0, "  Lower knob   /   X    Left - Right"),
            ]:
                ui.Label(title)
                ui.FloatSlider(
                    model=sliders[i], min=-150, max=150, format="%.1f deg", height=22
                )
            readout = ui.Label("")
            ui.Button("Center both axes", height=26, clicked_fn=reset)

            def camera(name):
                vp.camera_path = "/World/" + name

            with ui.HStack(height=26):
                for name in ("Fit", "Controls", "Overview"):
                    ui.Button(name, clicked_fn=lambda k=name: camera(k))
    steps = 0
    cmd = np.zeros(2)
    while app.is_running():
        if drag:
            if inp.get_mouse_value(mouse, carb.input.MouseInput.LEFT_BUTTON):
                drag_to(inp.get_mouse_coords_pixel(mouse)[0])
            else:
                drag.clear()
        if smoke and steps in (12, 60, 108):
            if steps == 108:
                reset()
            else:
                begin(int(steps == 60), 0)
                drag_to(drag[1] + 60)
                drag.clear()
        if world.is_playing():
            target = np.array([m.as_float for m in sliders])
            cmd += np.clip(target - cmd, -3.0, 3.0)
            apply(cmd)
            world.step(render=True)
        else:
            app.update()
            continue
        q = state()
        readout.text = f"  X  {q[2]:+.2f} mm        Y  {q[3]:+.2f} mm"

        def project(x, y, z):
            p = vp.world_to_ndc.Transform(Gf.Vec3d(float(x), float(y), float(z)))
            return np.array(
                [
                    (p[0] + 1) * overlay.computed_width / 2,
                    (1 - p[1]) * overlay.computed_height / 2,
                ]
            )

        y = 0.042 + q[3] / 1000
        centers = [project(0.129, y, z) for z in (0.087, 0.120)]
        size = float(np.clip(np.linalg.norm(centers[1] - centers[0]) * 0.83, 6, 100))
        for c, (pl, rect) in zip(centers, knobs):
            pl.visible = str(vp.camera_path) == "/World/Controls"
            pl.offset_x = float(c[0] - size / 2)
            pl.offset_y = float(c[1] - size / 2)
            pl.width = rect.width = ui.Pixel(size)
            pl.height = rect.height = ui.Pixel(size)
        steps += 1
        if smoke and steps in (55, 103, 151):
            print("UI_TEST", steps, centers, size, q, flush=True)
            expected = {55: [15, 0], 103: [15, 12], 151: [0, 0]}[steps]
            assert np.max(np.abs(q[2:] - expected)) < 0.1
            if steps == 151:
                break
    overlay.clear()
    panel.visible = False
