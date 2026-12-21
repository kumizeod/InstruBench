"""Versioned evaluation protocol. Distances in metres, angles in radians."""

from dataclasses import dataclass
from statistics import median
import math
import numpy as np
from tool_eval.controller import pose
from tool_eval.levels import schedule


@dataclass(frozen=True)
class Task:
    instruction: str
    depth: float
    gap: float
    goal: float
    mode: str
    reach: float


TASKS = {
    "H1": Task(
        "从沙发缝中提起硬币，保持在坐垫上方", 0.034, 0.003, 0.056, "lift", -0.034
    ),
    "H2": Task(
        "从遥控器电池仓夹起电池，保持在仓口上方", 0.0086, 0.010, 0.026, "lift", -0.009
    ),
    "H3": Task("按住路由器复位键", 0.009, 0.001, 0.002, "press", -0.008),
    "I1": Task(
        "沿 T 形槽向正 X 推动垫圈，完全移出右端", 0.0279, 0.011, 0.153, "slide", -0.027
    ),
    "I2": Task(
        "从上方看逆时针松开一字螺钉至少 45 度",
        0.006,
        0.001,
        math.pi / 4,
        "turn",
        -0.005,
    ),
    "I3": Task("拔出定位销并保持在夹具上方", 0.004, 0.006, 0.035, "lift", -0.012),
}
HZ = 480
RATE = 20
HOLD = 6
TIMEOUT = 6


def plans(c, tasks, level, cases):
    return [
        (key, noise)
        for t in tasks
        for key, noise in schedule(t, ["bare"], level, cases, c).items()
    ]


def reference(task, time, noise=None):
    """Fixed state-informed IK plan. P1/P2 affect approach, P3 only insertion."""
    spec = TASKS[task]

    def ramp(a, b):
        u = min(1, max(0, (time - a) / (b - a)))
        return u * u * (3 - 2 * u)

    align = ramp(0.15, 1)
    enter = ramp(1.25, 2.25)
    close = ramp(2.25, 2.6)
    work = ramp(2.65, 4.45)
    x = 0.48
    y = 0.00725 if spec.mode in ("turn", "press", "slide") else 0.0
    if spec.mode == "slide":
        x += -0.015 + 0.18 * work
    h = (
        0.112 - 0.087 * align + enter * (spec.reach - 0.007 - 0.025)
    )  # IK datum is 7 mm below the pad ends
    g = 0.024 + (spec.gap - 0.024) * align
    yaw = 0.0
    if spec.mode == "lift":
        g += (0.0005 - spec.gap) * close
        h += 0.10 * work
    elif spec.mode == "press":
        h -= 0.003 * work
    elif spec.mode == "turn":
        yaw = 1.05 * work
    if noise:
        scale = (
            ramp(1.25, 1.8) if noise["kind"] == "P3" else align * (1 - ramp(1.25, 2.25))
        )
        dx, dy, dz = np.array(noise["world"]) * scale
        if noise["kind"] == "P2":
            yaw += dz
        else:
            x += dx
            y -= dy  # IK yaw uses atan2(-y, x), so +world Y reduces this offset.
            h += dz
    q = pose(np.hypot(x, y), 0.24 + h, g)
    q[[0, 5]] += np.arctan2(-y, x)
    q[5] -= yaw
    return q


def progress(task, delta, rotation):
    mode = TASKS[task].mode
    if mode == "turn":
        return math.atan2(rotation[1, 0], rotation[0, 0])
    if mode == "press":
        return -float(delta[2])
    return float(delta[0 if mode == "slide" else 2])


class Judge:
    def __init__(self, task):
        self.task = task
        self.spec = TASKS[task]
        self.collision = False
        self.grip = False
        self.touched = False
        self.hold = 0
        self.counts = {}
        self.grasp_steps = 0
        self.pads = False
        self.current_contact = False

    def sample(self, forces):
        pads = []
        for name in ("leftPad", "rightPad"):
            pads.append(forces.get("Target|" + name, 0) >= 0.02)
        self.pads = all(pads)
        self.current_contact = any(pads)
        self.touched |= any(pads)
        self.grasp_steps = self.grasp_steps + 1 if self.pads else 0
        self.grip |= self.grasp_steps >= HZ // 4
        for link in ("leftPad", "rightPad", "arm"):
            for obj in ("Housing", "Table", "Floor", "Witness", "Target"):
                if obj == "Target" and link != "arm":
                    continue
                k = "|".join(sorted([obj, link]))
                self.counts[k] = (
                    self.counts.get(k, 0) + 1 if forces.get(k, 0) >= 0.15 else 0
                )
                if self.counts[k] >= 2:
                    self.collision = True

    def tick(self, value, speed, spin, clear=True, *, on_shelf=False):
        good = self.touched and not self.collision and value >= self.spec.goal
        if self.spec.mode == "lift":
            good &= self.grip and self.pads and clear
        if self.spec.mode == "slide":
            good &= on_shelf
        if self.spec.mode == "press":
            good &= self.current_contact
        good &= speed < 0.002 and spin < math.radians(3)
        self.hold = self.hold + 1 if good else 0
        return self.hold >= HOLD


def metrics(rows):
    def pct(items, key):
        return 100 * sum(r[key] for r in items) / len(items) if items else None

    out = {}
    for task in sorted({r["task"] for r in rows}):
        part = [r for r in rows if r["task"] == task]
        conditions = {
            k: pct([r for r in part if r["condition"] == k], "success")
            for k in sorted({r["condition"] for r in part})
        }
        wins = [r for r in part if r["success"]]
        lift = TASKS[task].mode == "lift"
        out[task] = dict(
            N=len(part),
            SR_pct=pct(part, "success"),
            CR_pct=pct(part, "collision"),
            GSR_pct=pct(part, "grip") if lift else None,
            CSR_pct=pct([r for r in part if r["grip"]], "success") if lift else None,
            conditions_pct=conditions,
            Worst_SR_pct=min(conditions.values()) if len(conditions) > 1 else None,
            Time_s=median(r["time_s"] for r in wins) if wins else None,
            Path_m=median(r["path_m"] for r in wins) if wins else None,
        )
    return out
