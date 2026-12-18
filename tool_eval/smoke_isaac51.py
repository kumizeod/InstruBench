"""Ubuntu / Isaac Sim 5.1 standalone integration check. No task performance data."""
from pathlib import Path
import sys

from isaacsim import SimulationApp


def run():
    import numpy as np
    from isaacsim.core.api import World
    from isaacsim.core.api.objects import DynamicCuboid

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from tool_eval.isaac51 import Sampler, add_contact_view
    from tool_eval.trial import Rules

    world = World(physics_dt=1 / 480, rendering_dt=1 / 60, stage_units_in_meters=1)
    world.scene.add_default_ground_plane()
    DynamicCuboid(prim_path="/World/Probe", name="probe", position=np.array([0., 0., 0.5]),
                  size=0.1, mass=1.)
    probe = add_contact_view(world, "probe_contacts", "/World/Probe",
                             ["/World/defaultGroundPlane/GroundPlane/CollisionPlane"])
    world.reset()
    # The probe falls 0.45 m. Label the floor forbidden only for this sensor check.
    sampler = Sampler(world, probe, {("probe->floor",): probe}, Rules(.1, .1, 1., 1.))
    for i in range(480):
        world.step(render=False)
        result = sampler.sample(unsupported=True, held=False, goal=False)
        if i < 48 and sampler.trial.events:
            raise RuntimeError("unexpected contact during free fall")
    if not (result and result.status == "timeout" and result.collision
            and not result.success and .4 < result.path_m < 1.0):
        raise RuntimeError(f"unexpected sensor output: {result}")
    print("InstruBench physics smoke PASS", result, sampler.trial.events[0], flush=True)


if __name__ == "__main__":
    app = SimulationApp({"headless": True, "multi_gpu": False})
    try:
        run()
    finally:
        app.close()
