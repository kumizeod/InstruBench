from pathlib import Path
import os, sys, json, traceback

os.chdir(Path(__file__).resolve().parent)
from isaacsim import SimulationApp

gui = True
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

    assert open_stage(
        str(
            Path(
                "empty.usda" if "--empty" in sys.argv else "MI52-N-6Well.usdc"
            ).resolve()
        )
    )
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

    from controls import interact

    interact(app, world, apply, state, "--smoke" in sys.argv)
finally:
    app.close()
