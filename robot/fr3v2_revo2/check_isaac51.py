"""Check both FR3 V2 + Revo 2 assets in Isaac Sim 5.1, without saving the stage."""

from pathlib import Path
import xml.etree.ElementTree as ET
from isaacsim import SimulationApp

ROOT = Path(__file__).resolve().parent
app = SimulationApp(dict(headless=True, multi_gpu=False))
try:
    import numpy as np
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.stage import open_stage
    from isaacsim.core.utils.types import ArticulationAction

    for side in ("left", "right"):
        name = f"fr3v2_revo2_{side}"
        urdf = ROOT / "urdf" / (name + ".urdf")
        robot = ET.parse(urdf)
        for mesh in robot.iter("mesh"):
            assert (urdf.parent / mesh.get("filename")).is_file()
        joints = robot.findall("joint[@type='revolute']")
        followers = [j for j in joints if j.find("mimic") is not None]
        assert len(joints) == 18 and len(followers) == 5
        if not open_stage(str(ROOT / "usd" / name / (name + ".usda"))):
            raise RuntimeError(name)
        for _ in range(10):
            app.update()
        world = World(physics_dt=1 / 240, stage_units_in_meters=1)
        arm = world.scene.add(SingleArticulation("/" + name, name="robot"))
        world.reset()
        assert set(arm.dof_names) == {j.get("name") for j in joints}
        initial = arm.get_joint_positions().copy()
        for _ in range(80):
            world.step(render=False)
        np.testing.assert_allclose(arm.get_joint_positions(), initial, atol=0.03)
        ids = [arm.dof_names.index(j.find("mimic").get("joint")) for j in followers]
        arm.apply_action(
            ArticulationAction(
                joint_positions=np.full(5, 0.35, dtype=np.float32),
                joint_indices=np.array(ids),
            )
        )
        for _ in range(160):
            world.step(render=False)
        q = dict(zip(arm.dof_names, arm.get_joint_positions()))
        for j in followers:
            mimic = j.find("mimic")
            source = q[mimic.get("joint")]
            assert abs(source - 0.35) < 0.03, q
            assert (
                abs(q[j.get("name")] - float(mimic.get("multiplier")) * source) < 0.03
            ), q
        print("PASS", name, flush=True)
        world.stop()
        world.clear_all_callbacks()
        World.clear_instance()
finally:
    app.close()
