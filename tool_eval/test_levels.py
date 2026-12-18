"""Offline interface checks, independent of Isaac runtime."""

import json, unittest
from pathlib import Path
import numpy as np
from .agent import Observation, Action, rollout
from .levels import schedule, load
from .perturb import sample, GripTrace, KINDS
from .controller import program
from .scoring import Outcome, evaluate

C = json.loads((Path(__file__).parent / "configs/t03.json").read_text())


class OtherTask:
    task = "Hook"

    def run(self, app, c, key, folder, mode, gui, noise):
        ok = noise is None or noise["kind"] != "P2"
        return Outcome(True, ok, False, False, "ok" if ok else "timeout", 2, 0.2), dict(
            reason=None
        )


class Stub:
    limits = ((-1, 1),)
    max_actions = 2

    def observe(self):
        return Observation("Lift", (0.0,), b"abc", (1, 1))

    def step(self, a):
        return True

    def finish(self, status):
        return status


class Policy:
    def reset(self):
        pass

    def act(self, obs):
        return Action((0.0,))


class Levels(unittest.TestCase):
    def test_other_task_and_separate_denominators(self):
        task = load("tool_eval.test_levels:OtherTask")
        for level, n in [(1, 2), (2, 6), (3, 2)]:
            plan = schedule(task.task, ["A", "B"], level, [1, 2], C)
            data = {
                k: task.run(None, C, k, None, "normal", False, v)[0]
                for k, v in plan.items()
            }
            for r in evaluate(plan, data):
                self.assertEqual(r["N"], n)
                self.assertEqual(r["common_n"], 4 if level == 2 else 2)
                self.assertEqual(r["Worst_SR_pct"], 0 if level == 2 else None)
                self.assertEqual(r["Time_s"], 2)

    def test_shared(self):
        a = schedule("Hook", ["A", "B"], 2, range(1, 11), C)
        b = schedule("Hook", ["B", "A"], 2, range(1, 11), C)
        self.assertEqual(a, b)
        for (_, tool, kind, case), noise in a.items():
            self.assertEqual(noise, a["Hook", "A", kind, case])
            self.assertEqual(noise["kind"], kind)
        self.assertTrue(
            all(v is None for v in schedule("Hook", ["A"], 1, [1, 2], C).values())
        )
        with self.assertRaises(ValueError):
            schedule("Hook", ["A"], 2, [1, 1], C)

    def test_frames(self):
        p = sample(C, "P3", "01")
        self.assertAlmostEqual(np.linalg.norm(p["world"]), 0.003)
        self.assertAlmostEqual(abs(p["world"][2]), 0.0015)

    def test_disjoint_injection(self):
        c = dict(C, control_hz=60)
        _, nom = program(c, "normal")
        for k in KINDS:
            _, noisy = program(c, "normal", sample(c, k, "01"))
            for idx, grasp in [(45, True), (240, False)]:
                self.assertEqual(
                    np.array_equal(nom[idx], noisy[idx]), grasp == (k == "P3")
                )
        for mode in ("spill", "drop", "timeout", "partial", "neighbor", "miss"):
            self.assertEqual(len(program(c, mode)[1]), len(nom))

    def test_offset_not_slip(self):
        track = GripTrace(((0, 0, 0), (1, 0, 0, 0)), C["grip"])

        def read(x, pads=(1, 1)):
            return track.read(((x, 0, 0), (1, 0, 0, 0)), pads, True)

        held, d = read(0.005)
        self.assertTrue(held)
        self.assertEqual(d["offset"]["m"][0], 0.005)
        self.assertEqual(d["slip"]["m"][0], 0)
        self.assertFalse(read(0.009)[0])
        self.assertFalse(read(0.009)[0])
        self.assertFalse(read(0.005, (0, 1))[0])

    def test_public(self):
        self.assertEqual(rollout(Policy(), Stub()), "done")
        with self.assertRaises(TypeError):
            Observation("test", (0.0,), contacts=True)
        with self.assertRaises(ValueError):
            Observation("test", (float("nan"),))
        env = Stub()
        env.observe = lambda: dict(joints=[1], segmentation=[])
        with self.assertRaises(ValueError):
            rollout(Policy(), env)

    def test_actions(self):
        p = Policy()
        for x in (float("nan"), 2):
            p.act = lambda obs: Action((x,))
            self.assertEqual(rollout(p, Stub()), "crash")
        env = Stub()
        env.step = lambda action: False
        self.assertEqual(rollout(Policy(), env), "timeout")
