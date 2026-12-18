"""Online judgement from observations taken at every completed physics step."""
from dataclasses import dataclass
from math import ceil, dist, isclose, isfinite

from .scoring import Outcome


def xyz(point):
    p = tuple(float(v) for v in point)
    if len(p) != 3 or not all(map(isfinite, p)):
        raise ValueError("expected finite world xyz in metres")
    return p


@dataclass(frozen=True)
class Rules:
    grip_s: float
    goal_s: float
    timeout_s: float
    force_n: float
    contact_steps: int = 1
    max_jump_m: float | None = None

    def __post_init__(self):
        if not all(isfinite(v) and v > 0 for v in (self.grip_s, self.goal_s, self.timeout_s, self.force_n)):
            raise ValueError("windows, deadline and force threshold must be positive and finite")
        if type(self.contact_steps) is not int or self.contact_steps < 1:
            raise ValueError("invalid contact window")
        if self.max_jump_m is not None and not (isfinite(self.max_jump_m) and self.max_jump_m > 0):
            raise ValueError("invalid trajectory bound")


class Trial:
    """Each input describes the just-completed step. No reinitialization on a retry."""

    def __init__(self, rules, dt, start_xyz, forbidden_pairs):
        if not isfinite(dt) or dt <= 0:
            raise ValueError("invalid physics step")
        self.rules = rules
        self.dt = dt
        self.previous = xyz(start_xyz)
        self.path = 0.0
        self.steps = self.grip_ticks = self.goal_ticks = 0
        self.grip = self.violation = False
        pairs = tuple(forbidden_pairs)
        self.streak = dict.fromkeys(pairs, 0)
        if not pairs or len(pairs) != len(self.streak) or not all(pairs):
            raise ValueError("supply unique forbidden pair names")
        self.events = []
        self.result = None
        # PhysX can expose a float32 timestep, e.g. 1/480 rounded to 32 bits.
        def ticks(seconds):
            count = seconds / dt
            return round(count) if isclose(count, round(count), rel_tol=1e-7) else ceil(count)

        self.grip_needed = ticks(rules.grip_s)
        self.goal_needed = ticks(rules.goal_s)
        self.deadline = round(rules.timeout_s / dt)
        if not isclose(self.deadline * dt, rules.timeout_s, rel_tol=1e-7) or self.deadline < 1:
            raise ValueError("timeout must be a whole number of steps")

    def step(self, position, forces_n, *, unsupported, held, goal, violation=False, stop=None):
        if self.result is not None:
            raise RuntimeError("trial already closed")
        if stop not in (None, "abort", "crash"):
            raise ValueError("unknown early termination")
        if any(type(v) is not bool for v in (unsupported, held, goal, violation)):
            raise ValueError("supply explicit boolean observations")
        p = xyz(position)
        if forces_n.keys() != self.streak.keys() or not all(
                isfinite(f) and f >= 0 for f in forces_n.values()):
            raise ValueError("missing or invalid forbidden pair forces")
        if self.rules.max_jump_m is not None and dist(self.previous,p) > self.rules.max_jump_m:
            raise RuntimeError("gripper reference jumped")
        self.steps += 1
        self.path += dist(self.previous, p)
        self.previous = p
        for pair, force in forces_n.items():
            self.streak[pair] = self.streak[pair] + 1 if force >= self.rules.force_n else 0
            if self.streak[pair] == self.rules.contact_steps:
                self.events.append(dict(pair=pair, time_s=self.steps * self.dt, force_n=force))

        self.violation |= violation
        stable = unsupported and held
        if not self.grip:
            self.grip_ticks = self.grip_ticks + 1 if stable else 0
            self.grip = self.grip_ticks >= self.grip_needed
        else:
            # Keep the initial grip in G even if the tool is subsequently lost.
            self.violation |= not stable
            self.goal_ticks = self.goal_ticks + 1 if stable and goal else 0

        if stop:
            return self.finish(stop)
        if self.goal_ticks >= self.goal_needed:
            return self.finish("ok")
        if self.steps >= self.deadline:
            return self.finish("timeout")
        return None

    def finish(self, status):
        """Close early with abort/crash only when complete telemetry is available."""
        if self.result is not None:
            raise RuntimeError("trial already closed")
        self.result = Outcome(self.grip, self.goal_ticks >= self.goal_needed, bool(self.events),
                              self.violation, status, self.steps * self.dt, self.path)
        return self.result


def t03_out(tube_vertices, hole_origin, outward, clearance_m, lower, upper, *,
            correct_tube, controlled, no_external_support):
    """Use world-space enclosing vertices of the WHOLE tube, including the cap."""
    axis = xyz(outward)
    if abs(dist(axis, (0, 0, 0)) - 1) > 1e-6 or not isfinite(clearance_m) or clearance_m < 0:
        raise ValueError("need outward unit axis and nonnegative clearance")
    origin, lo, hi = xyz(hole_origin), xyz(lower), xyz(upper)
    points = [xyz(p) for p in tube_vertices]
    if len(points) < 4 or any(a >= b for a, b in zip(lo, hi)):
        raise ValueError("need enclosing vertices and a valid inspection box")
    if any(type(v) is not bool for v in (correct_tube, controlled, no_external_support)):
        raise ValueError("missing T03 observations")
    return correct_tube and controlled and no_external_support and all(
        sum((v - o) * a for v, o, a in zip(p, origin, axis)) >= clearance_m and
        all(low <= v <= high for v, low, high in zip(p, lo, hi))
        for p in points
    )
