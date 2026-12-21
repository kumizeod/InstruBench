"""Paired samples in SI; applied to a frozen nominal plan, never to scene state."""

import random
import numpy as np
from scipy.spatial.transform import Rotation

KINDS = ("P1", "P2", "P3")


def sample(config, kind, case):
    if kind == "standard":
        return None
    if kind not in KINDS:
        raise ValueError(kind)
    spec = config["perturbations"][kind]
    rng = random.Random(f"{config['seed']}/{kind}/{case}")
    direction = np.array(rng.choice(spec["directions"]), dtype=float)
    amplitude = float(rng.choice(spec["magnitudes"]))
    if (
        direction.shape != (3,)
        or not np.isfinite(direction).all()
        or not np.linalg.norm(direction)
        or not 0 < amplitude < float("inf")
    ):
        raise ValueError("invalid nonzero perturbation")
    local = direction / np.linalg.norm(direction) * amplitude
    frame = spec["frame"]
    world = (
        local
        if frame == "world"
        else Rotation.from_quat(config["frames"][frame]).apply(local)
    )
    return dict(
        kind=kind,
        frame=frame,
        local=local.tolist(),
        world=world.tolist(),
        unit="rad" if kind == "P2" else "m",
        seed=config["seed"],
        case=case,
    )


class GripTrace:
    """Latch first unsupported bilateral pose. Never rebase to follow slip."""

    def __init__(self, nominal, grip):
        self.nominal = nominal
        self.grip = grip
        self.anchor = None

    def read(self, rel, pads, free):
        from .isaac51 import held_by_fingers

        def error(base):
            def rot(q):
                return Rotation.from_quat(np.roll(q, -1))

            return dict(
                m=(np.array(rel[0]) - base[0]).tolist(),
                rad=(rot(rel[1]) * rot(base[1]).inv()).as_rotvec().tolist(),
            )

        if self.anchor is None and free and min(pads) >= self.grip["min_n"]:
            self.anchor = (np.array(rel[0]).copy(), np.array(rel[1]).copy())
        slip = error(self.anchor) if self.anchor is not None else None
        held = held_by_fingers(rel, self.anchor or rel, pads, **self.grip)
        return held, dict(offset=error(self.nominal), slip=slip)
