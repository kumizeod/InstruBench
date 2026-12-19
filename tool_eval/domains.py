"""Six guarded-access tasks on one SR5 bench. All lengths in metres."""

import json
from pathlib import Path
import numpy as np
from .controller import program

ROOT = Path(__file__).parent
SPECS = json.loads((ROOT / "configs/domains.json").read_text())


class Bench:
    config = ROOT / "configs/t03.json"
    assets = ("robot/sr5_rg75/usd", "tool_eval/hardware")

    def __init__(self, task):
        self.task = task

    def setup(self, c):
        c.update(
            cell=SPECS[self.task],
            tools={
                "key": dict(
                    mass=0.035, com=[0, 0, -0.012], inertia=[4e-5, 5e-5, 1.1e-5]
                )
            },
            phases_s=[0.5, 0.4, 0.55, 0.18, 0.75, 0.55, 0.4, 0.12, 0.55, 0.65],
            slot=0.009,
            depth=0.034,
            tip=0.105,
            fixture_x=0.48,
            deck=0.24,
        )
        c["perturbations"]["P3"].update(
            frame="world", directions=[[0, 1, 0], [0, -1, 0]], magnitudes=[0.001]
        )

    def run(self, app, c, key, folder, mode, gui, noise):
        from .episode51 import episode

        return episode(app, c, key, folder, mode, gui, noise, bench=True)


def trajectory(c, noise, checkpoints, bare):
    x, _, z = c["pickup"]
    a = c["cell"]
    op, cl = c["open"], c["close"]
    start = c["fixture_x"] + a["start"]
    top = c["deck"] - c["depth"]
    seat = top + c["tip"] + a["seat"]
    h = c["transfer_height"]
    states = [
        (x, z + c["approach_clearance"], op),
        (x, z, op),
        (x, z, cl),
        (x, h, cl),
        (x, h, cl),
        (start, h, cl),
        (start, c["deck"] + c["tip"] + 0.014, cl),
        (start, seat, cl),
        (start, seat, cl),
        (start + a["dx"], seat + a["dz"], cl),
        (start + a["dx"], seat + a["dz"], cl),
    ]
    if bare:
        # Align one distal pad with the slot. Probe until the solid guard arrests it.
        start = c["fixture_x"]
        states = (
            [(start, c["deck"] + 0.065, 0.001)] * 5
            + [(start, c["deck"] + 0.04, 0.001)] * 2
            + [(start, top - 0.012, 0.001)] * 4
        )
    else:
        return program(
            c, "normal", noise, checkpoints, waypoints=states, turn=a.get("turn", 0)
        )
    # centre the left finger on the target. Its local centre is +7.25 mm.
    from .controller import pose

    def aim(z):
        q = pose(np.hypot(start, 0.00725), z, 0.001)
        q[[0, 5]] += np.arctan2(-0.00725, start)
        return q

    home = aim(states[0][1])
    commands = []
    for prev, end, duration in zip(states, states[1:], c["phases_s"]):
        n = round(c["hz"] * duration)
        for i in range(n):
            u = (i + 1) / n
            commands.append(aim(prev[1] + (end[1] - prev[1]) * u * u * (3 - 2 * u)))
    return home, commands


def progress(a, position, origin, q):
    if a.get("turn"):
        return (
            float(2 * np.arctan2(q[2], q[3]) % (2 * np.pi) + np.pi) % (2 * np.pi)
            - np.pi
        )
    return float(np.dot(position - origin, a["direction"]))
