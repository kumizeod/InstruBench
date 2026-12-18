"""Isaac Sim 5.1, NumPy backend, SI stage. Import after starting SimulationApp."""
import csv
import json
from math import acos, dist, hypot, isfinite, pi

from .scoring import KEY, LOG, read
from .trial import Trial, xyz


def add_contact_view(world, name, source, targets):
    """Call before world.reset(). Use one source shape and ordered exact collider paths."""
    from isaacsim.core.prims import RigidPrim
    targets = list(targets)
    import omni.usd
    from pxr import UsdPhysics as P
    stage = omni.usd.get_context().get_stage()
    for path in targets:
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.HasAPI(P.CollisionAPI) or not P.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
            raise ValueError(f"missing or disabled target collider: {path}")
    if not targets or len(set(targets)) != len(targets):
        raise ValueError("provide unique target collider paths")
    return world.scene.add(RigidPrim(
        prim_paths_expr=source, name=name, track_contact_forces=True,
        contact_filter_prim_paths_expr=targets,
    ))


def position(view):
    positions, _ = view.get_world_poses()
    if positions is None or len(positions) != 1:
        raise ValueError("expected one gripper reference")
    return xyz(positions[0])


def forces_n(view, dt, count):
    if not isfinite(dt) or dt <= 0 or count < 1:
        raise ValueError("invalid contact dt or filter count")
    matrix = view.get_contact_force_matrix(dt=dt)
    if matrix is None or len(matrix) != 1 or len(matrix[0]) != count:
        raise ValueError("missing or ambiguous contact matrix")
    return tuple(hypot(*xyz(vector)) for vector in matrix[0])


def _unit(q):
    q = tuple(map(float, q))
    norm = hypot(*q)
    if len(q) != 4 or not isfinite(norm) or norm == 0:
        raise ValueError("invalid orientation")
    return tuple(v / norm for v in q)


def _mul(a, b):
    w, x, y, z = a
    r, i, j, k = b
    return (w*r - x*i - y*j - z*k, w*i + x*r + y*k - z*j,
            w*j - x*k + y*r + z*i, w*k + x*j - y*i + z*r)


def relative_pose(gripper, tool):
    """T_gripper^-1 T_tool for two single-body views. Isaac Core uses wxyz."""
    gp, gq = gripper.get_world_poses()
    tp, tq = tool.get_world_poses()
    if any(v is None or len(v) != 1 for v in (gp, gq, tp, tq)):
        raise ValueError("need one gripper frame and one tool body")
    w, x, y, z = _unit(gq[0])
    inverse = (w, -x, -y, -z)
    delta = tuple(t - g for t, g in zip(xyz(tp[0]), xyz(gp[0])))
    return _mul(_mul(inverse, (0., *delta)), (w, x, y, z))[1:], _mul(inverse, _unit(tq[0]))


def held_by_fingers(pose, nominal, pad_forces_n, *, min_n, tolerance_m, tolerance_rad):
    """Bilateral grip with a calibrated nominal tool pose in the gripper frame."""
    if not all(isfinite(v) and v > 0 for v in (min_n, tolerance_m, tolerance_rad)) or tolerance_rad > pi:
        raise ValueError("invalid grip tolerances")
    left, right = pad_forces_n
    if not all(isfinite(f) and f >= 0 for f in (left, right)):
        raise ValueError("invalid pad forces")
    p, q = pose
    target, rotation = nominal
    dot = abs(sum(a*b for a, b in zip(_unit(q), _unit(rotation))))
    angle = 2 * acos(min(1., dot))
    return bool(min(left, right) >= min_n and dist(xyz(p), xyz(target)) <= tolerance_m
                and angle <= tolerance_rad)


class Sampler:
    """One trial. Map a tuple of source->target labels to each filtered contact view."""

    def __init__(self, world, reference, contacts, rules):
        self.world = world
        self.reference = reference
        self.contacts = dict(contacts)
        self.start = world.current_time_step_index
        self.dt = world.get_physics_dt()
        if any(not isinstance(names, tuple) or not names for names in contacts):
            raise ValueError("use a tuple of pair names per view")
        self.trial = Trial(rules, self.dt, position(reference),
                           [name for names in contacts for name in names])

    def sample(self, **observations):
        """Call after exactly one world.step(render=False), including during approach."""
        if self.world.current_time_step_index != self.start + self.trial.steps + 1:
            raise RuntimeError("physics step skipped, duplicated or reset")
        if self.world.get_physics_dt() != self.dt:
            raise RuntimeError("physics dt changed")
        forces = {}
        for names, view in self.contacts.items():
            forces.update(zip(names, forces_n(view, self.dt, len(names))))
        return self.trial.step(position(self.reference), forces, **observations)


def collect(plan_path, log_path, events_path, start_case):
    """start_case(key) resets the scene and returns sampler, act and observe callbacks."""
    plan = read(plan_path, plan=True)
    with open(log_path, "x", encoding="utf-8", newline="") as log, \
            open(events_path, "x", encoding="utf-8") as events:
        writer = csv.DictWriter(log, fieldnames=LOG)
        writer.writeheader()
        for key in plan:
            sampler, act, observe = start_case(key)
            trial = sampler.trial
            while trial.result is None:
                act(trial.steps)
                sampler.world.step(render=False)
                sampler.sample(**observe())
            record = dict(zip(KEY, key), dt=sampler.dt, events=trial.events)
            events.write(json.dumps(record, ensure_ascii=False) + "\n")
            events.flush()
            writer.writerow(trial.result.row(key))
            log.flush()
