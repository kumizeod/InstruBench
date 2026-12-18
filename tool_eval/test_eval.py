import csv
import tempfile
import unittest
from dataclasses import replace
from itertools import product
from pathlib import Path

from .__main__ import render, synthetic
from .isaac51 import Sampler, collect, held_by_fingers, relative_pose
from .scoring import KEY, LOG, Outcome, evaluate, read, save
from .trial import Rules, Trial, t03_out

WIN = Outcome(True, True, False, False, "ok", 2., .4)
LOSS = replace(WIN, goal=False)
START = (0, 0, 0)
RULES = Rules(.2, .2, 1., 2., 2)


class Scoring(unittest.TestCase):
    def test_fixture_csv(self):
        data = synthetic()
        with tempfile.TemporaryDirectory() as d:
            plan, log = Path(d, "plan.csv"), Path(d, "log.csv")
            save(plan, KEY, (dict(zip(KEY, k)) for k in data))
            save(log, LOG, (v.row(k) for k, v in data.items()))
            r, = evaluate(read(plan, plan=True), read(log))
        self.assertEqual([r[k] for k in ("N", "held", "success", "collision_trials", "common_n")],
                         [80, 76, 66, 4, 66])
        self.assertEqual(r["worst_conditions"], "both")
        self.assertEqual([line.split()[-2] for line in render(r).splitlines()[3:10]],
                         ["95.00", "86.84", "82.50", "75.00", "12.40", "0.48", "5.00"])

    def test_only_common_successes(self):
        data = {("t", m, "c", str(i)): replace(WIN, time_s=t, path_m=t / 10)
                for m in "AB" for i, t in enumerate((1, 3, 7, 100))}
        data["t", "A", "c", "0"] = LOSS
        data["t", "B", "c", "3"] = LOSS
        data["other", "A", "c", "0"] = WIN
        other, a, b = evaluate(data, data)
        self.assertEqual(other["Time_s"], 2.)
        for r in (a, b):
            self.assertEqual((r["common_n"], r["Time_s"], r["Path_m"]), (2, 5., .5))
            self.assertIsNone(r["Worst_SR_pct"])
            self.assertEqual(r["SR_pct"], 75.)

    def test_no_common_or_grip(self):
        data = {("t", "A", "c", "0"): WIN, ("t", "B", "c", "0"): replace(LOSS, grip=False)}
        a, b = evaluate(data, data)
        self.assertIsNone(a["Time_s"])
        self.assertIsNone(a["Path_m"])
        self.assertIsNone(b["CSR_pct"])
        self.assertEqual(b["SR_pct"], 0)

    def test_failures_stay_in_denominator(self):
        rows = [WIN, replace(WIN, collision=True), replace(WIN, violation=True)]
        rows += [replace(LOSS, status=s) for s in ("timeout", "abort", "crash")]
        data = {("t", "A", str(i % 2), str(i)): v for i, v in enumerate(rows)}
        r, = evaluate(data, data)
        self.assertEqual((r["N"], r["held"], r["success"], r["collision_trials"]), (6, 6, 1, 1))
        self.assertAlmostEqual(r["SR_pct"], r["GSR_pct"] * r["CSR_pct"] / 100)

    def test_invalid_plan(self):
        a = ("t", "A", "c", "0")
        b = ("t", "A", "c", "1")
        for plan in ({a, b, ("t", "B", "c", "0")}, {a, b, ("t", "A", "d", "0")}):
            with self.assertRaises(ValueError):
                evaluate(plan, dict.fromkeys(plan, WIN))
        with self.assertRaises(ValueError):
            evaluate([a, b], {a: WIN})

    def test_invalid_log(self):
        row = WIN.row(("t", "A", "c", "0"))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d, "bad.csv")
            for rows in ([row, row], [dict(row, grip=0)], [dict(row, path_m="nan")],
                         [dict(row, collision="")], [dict(row, time_s=-1)], [dict(row, goal=2)]):
                with path.open("w", newline="") as f:
                    w = csv.DictWriter(f, fieldnames=LOG)
                    w.writeheader()
                    w.writerows(rows)
                with self.assertRaises(ValueError):
                    read(path)


class Physics(unittest.TestCase):
    def setUp(self):
        self.t = Trial(RULES, .1, START, ["wall", "tube"])

    def tick(self, p=START, wall=0., tube=0., unsupported=True, held=True, goal=False):
        return self.t.step(p, dict(wall=wall, tube=tube), unsupported=unsupported, held=held, goal=goal)

    def test_continuous_hold_retry_and_path(self):
        self.tick((.3, 0, 0))
        self.tick((.3, .4, 0), unsupported=False)
        self.tick()
        self.assertFalse(self.t.grip)
        self.tick(goal=True)
        self.tick(goal=True)
        self.tick()
        self.tick(goal=True)
        result = self.tick(goal=True)
        self.assertTrue(result.success)
        self.assertAlmostEqual(result.path_m, 1.2)
        self.assertAlmostEqual(result.time_s, .8)
        with self.assertRaises(RuntimeError):
            self.tick()

    def test_drop_after_grip(self):
        self.tick()
        self.tick()
        self.tick(held=False)
        self.tick(goal=True)
        r = self.tick(goal=True)
        self.assertTrue(r.grip and r.violation and not r.success)

    def test_contact_threshold_per_pair(self):
        self.tick(wall=2.)
        self.tick(tube=2.)
        self.assertFalse(self.t.events)
        self.tick(wall=2., tube=2., goal=True)
        r = self.tick(wall=3., tube=2., goal=True)
        self.assertEqual([e["pair"] for e in self.t.events], ["tube", "wall"])
        self.assertTrue(r.collision and not r.success)
        data = {("t", "A", "c", "0"): r}
        self.assertEqual(evaluate(data, data)[0]["collision_trials"], 1)

    def test_deadline_inclusive(self):
        for _ in range(8):
            self.tick()
        self.tick(goal=True)
        self.assertTrue(self.tick(goal=True).success)

    def test_timeout_and_bad_samples(self):
        with self.assertRaises(ValueError):
            self.tick(wall=float("nan"))
        for _ in range(10):
            r = self.tick(held=False)
        self.assertFalse(r.grip)
        self.assertEqual(r.status, "timeout")
        self.assertEqual(Trial(RULES, .00208333344199, START, ["wall"]).deadline, 480)

    def test_t03_clearance_and_support(self):
        def check(z, free=True):
            return t03_out(product([-.1, .1], [-.1, .1], [z, .4]), START, (0, 0, 1),
                           .05, (-1, -1, -1), (1, 1, 1), correct_tube=True, controlled=True,
                           no_external_support=free)
        self.assertFalse(check(.04))
        self.assertFalse(check(.1, False))
        self.assertTrue(check(.1))


class FakeWorld:
    current_time_step_index = 8

    def step(self, render):
        self.current_time_step_index += 1

    def get_physics_dt(self):
        return .1

    def get_world_poses(self):
        return [(0, 0, self.current_time_step_index / 10)], None

    def get_contact_force_matrix(self, dt):
        self.force_dt = dt
        return [[(0, 1.6, 1.2)]]


class Adapter(unittest.TestCase):
    def test_collect_and_rescore(self):
        def start(key):
            w = FakeWorld()
            w.get_contact_force_matrix = lambda dt: [[(0, 0, 0)]]
            sampler = Sampler(w, w, {("wall",): w}, RULES)

            def observe():
                stop = "crash" if key[3] == "2" and sampler.trial.steps == 3 else None
                return dict(unsupported=True, held=True, goal=True, stop=stop)

            return sampler, lambda step: None, observe

        with tempfile.TemporaryDirectory() as d:
            plan, log, events = (Path(d, name) for name in ("plan.csv", "log.csv", "events.jsonl"))
            plan.write_text("task,tool,condition,case_id\nt,A,c,1\nt,A,c,2\n", encoding="utf-8")
            collect(plan, log, events, start)
            r, = evaluate(read(plan, plan=True), read(log))
            self.assertEqual((r["N"], r["held"], r["success"], r["Time_s"]), (2, 2, 1, .4))
            self.assertEqual(len(events.read_text().splitlines()), 2)

    def test_rotated_gripper_and_bilateral_contact(self):
        g, t = FakeWorld(), FakeWorld()
        g.get_world_poses = lambda: ([(4, 5, 0)], [(1, 0, 0, 1)])
        t.get_world_poses = lambda: ([(4, 5.1, 0)], [(-1, 0, 0, -1)])
        measured = relative_pose(g, t)
        nominal = ((.1, 0, 0), (1, 0, 0, 0))
        limits = dict(min_n=1., tolerance_m=.01, tolerance_rad=.1)
        self.assertTrue(held_by_fingers(measured, nominal, (2., 2.), **limits))
        self.assertFalse(held_by_fingers(measured, nominal, (2., 0.), **limits))
        for pose in ((START, nominal[1]), (nominal[0], (0, 1, 0, 0))):
            self.assertFalse(held_by_fingers(pose, nominal, (2., 2.), **limits))

    def test_steps_and_force_units(self):
        w = FakeWorld()
        s = Sampler(w, w, {("wall",): w}, RULES)
        signals = dict(unsupported=True, held=True, goal=False)
        with self.assertRaises(RuntimeError):
            s.sample(**signals)
        for _ in range(2):
            w.current_time_step_index += 1
            s.sample(**signals)
        self.assertEqual(w.force_dt, .1)
        self.assertAlmostEqual(s.trial.path, .2)
        self.assertEqual(len(s.trial.events), 1)
        w.current_time_step_index += 2
        with self.assertRaises(RuntimeError):
            s.sample(**signals)

    def test_sensor_loss(self):
        w = FakeWorld()
        s = Sampler(w, w, {("wall",): w}, RULES)
        w.current_time_step_index += 1
        w.get_contact_force_matrix = lambda dt: None
        with self.assertRaises(ValueError):
            s.sample(unsupported=True, held=True, goal=False)


if __name__ == "__main__":
    unittest.main()
