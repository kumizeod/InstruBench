"""Offline score regression, including traces recorded by Isaac Sim."""

import json
from pathlib import Path
import unittest
from tasks import TASKS, HOLD, setup, score


class TestScores(unittest.TestCase):
    def test_seeds(self):
        for t in TASKS:
            for seed in range(12):
                self.assertEqual(setup(t, seed), setup(t, seed))
        self.assertEqual(
            {setup("insert", i)["slot"] for i in range(12)}, set(range(1, 13))
        )

    def test_no_credit(self):
        self.assertIn(
            "key", score("door", dict(clicked=3, state="Released", angle_deg=1.65))
        )
        self.assertIn("gap", score("door", dict(clicked=4, state="Open", angle_deg=64)))
        self.assertIn(
            "lead", score("lid", dict(turns=3.5, lift_mm=7, lead_error_mm=0.6))
        )
        self.assertIn(
            "both_knobs",
            score("stage", dict(knobs_deg=[20, 0], xy_mm=[6, 8], goal_mm=[6, 8])),
        )
        good = dict(
            speed_mm_s=0.0,
            spin_deg_s=0.0,
            held=False,
            supported=True,
            delta_mm=[0, 0, 0],
            tilt_deg=0.0,
            yaw_deg=0.0,
            picked_outside=True,
            entered=True,
            contacts=["/World/Device/weighing_pan/GeomHull"],
            axial_mm=0.0,
            radial_mm=0.0,
        )
        for task in ["plate", "insert", "pan"]:
            self.assertFalse(score(task, good))
            for k, v in [
                ("held", True),
                ("supported", False),
                ("speed_mm_s", 3.0),
                ("tilt_deg", 7.0),
            ]:
                self.assertTrue(score(task, dict(good, **{k: v})))
        for missing in ("entered", "picked_outside"):
            self.assertIn(missing, score("pan", dict(good, **{missing: False})))
        self.assertIn(
            "pan_only",
            score("pan", dict(good, contacts=good["contacts"] + ["/World/Table"])),
        )
        self.assertIn(
            "isolated",
            score(
                "remove",
                dict(good, held=True, axial_mm=75, bottom_mm=230, contacts=["rotor"]),
            ),
        )

    def test_pan_route(self):
        for seed in range(100):
            x, y, z = setup("pan", seed)["start_mm"]
            self.assertGreaterEqual(x, 180)
            self.assertEqual(z, 10)
        for seed in (0, 5):
            path = Path(__file__).parent / "verified" / f"expert-pan-{seed}.json"
            obs = [item["observation"] for item in json.loads(path.read_text())]
            self.assertLess(max(map(abs, obs[0]["doors_mm"].values())), 0.1)
            for o in obs:
                self.assertLess(abs(o["doors_mm"]["left_door_slide"]), 0.1)
                self.assertLess(abs(o["doors_mm"]["top_door_slide"]), 0.1)
            # Closed right pane occupies X=92.5..95.5 and starts at Y=-53 mm.
            passage = [o for o in obs if 82.5 <= o["xyz_mm"][0] <= 105.5]
            self.assertTrue(passage)
            for o in passage:
                clearance = o["doors_mm"]["right_door_slide"] - 53 - o["xyz_mm"][1] - 10
                self.assertGreater(clearance, 20)
            blocked = path.with_name(f"negative-pan-{seed}.json")
            stops = [r["observation"] for r in json.loads(blocked.read_text())]
            self.assertTrue(
                any(
                    "/right_door/Collisions/pane/" in p
                    for o in stops
                    for p in o["contacts"]
                )
            )
            self.assertAlmostEqual(min(o["xyz_mm"][0] for o in stops), 105.5, delta=0.2)
            self.assertFalse(any(o["entered"] for o in stops))
            self.assertFalse(obs[0]["held"])
            self.assertEqual(obs[0]["contacts"], ["/World/Table"])
            self.assertGreater(obs[0]["xyz_mm"][0], 160)
            self.assertTrue(
                any(
                    o["held"] and o["xyz_mm"][0] > 160 and o["xyz_mm"][2] > 140
                    for o in obs
                )
            )
            self.assertTrue(any(o["held"] and o["entered"] for o in obs))
            for o in obs:
                self.assertTrue(
                    all(
                        p == "/World/Table" or "/weighing_pan/" in p
                        for p in o["contacts"]
                    )
                )
            for o in obs[-HOLD:]:
                self.assertFalse(score("pan", o))

    def test_recordings(self):
        root = Path(__file__).parent
        for dirname in ["verified", "slots", "gentle"]:
            report = root / dirname / "results.json"
            if not report.exists():
                self.skipTest(f"{dirname} recordings missing")
            rows = json.loads(report.read_text())
            expected = (
                {
                    (p, t, s)
                    for p in ("expert", "negative")
                    for t in TASKS
                    for s in (0, 5)
                }
                if dirname == "verified"
                else {
                    ("example_policy", t, i)
                    for t in ("insert", "remove")
                    for i in range(12)
                }
            )
            if dirname == "gentle":
                expected = {("gentle", "insert", seed) for seed in range(12)}
            self.assertEqual(
                {(r["policy"], r["task"], r["seed"]) for r in rows}, expected
            )
            self.assertEqual(len(rows), len(expected))
            for row in rows:
                t = row["task"]
                path = report.parent / "{policy}-{task}-{seed}.json".format(**row)
                trace = json.loads(path.read_text())
                self.assertEqual(len(trace), row["steps"] + 1)
                self.assertTrue(score(t, trace[0]["observation"]))
                count = 0
                for i, item in enumerate(trace[1:], 1):
                    failed = score(t, item["observation"])
                    self.assertEqual(item["failed"], failed)
                    count = 0 if failed else count + 1
                    self.assertEqual(count, item["stable_steps"])
                    self.assertEqual(item["reward"], int(count >= HOLD))
                    self.assertEqual(i, item["observation"]["step"])
                self.assertEqual(row["success"], count >= HOLD)
                if not row["success"]:
                    self.assertEqual(row["steps"], TASKS[t][2])
                if dirname == "verified":
                    self.assertEqual(
                        row["success"], row["policy"] != "negative", path.name
                    )


if __name__ == "__main__":
    unittest.main()
