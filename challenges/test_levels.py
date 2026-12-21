import json, math, unittest
from pathlib import Path
import numpy as np
from .protocol import TASKS, HOLD, Judge, plans, reference, progress, metrics

CFG = json.loads(
    (Path(__file__).resolve().parents[1] / "tool_eval/configs/bench.json").read_text()
)


class ProtocolTests(unittest.TestCase):
    def test_pairing(self):
        for level, num in [(1, 12), (2, 36), (3, 12)]:
            batch = plans(CFG, TASKS, level, [1, 2])
            self.assertEqual(len(batch), num)
            self.assertEqual(
                dict(batch), dict(plans(CFG, reversed(TASKS), level, [2, 1]))
            )
            self.assertTrue(
                all((noise is not None) == (level == 2) for key, noise in batch)
            )

    def test_no_mixing(self):
        for (task, _, cond, _), noise in plans(CFG, TASKS, 2, [1]):
            for instant in (0, 1, 1.7, 2.4):
                changed = not np.allclose(
                    reference(task, instant), reference(task, instant, noise)
                )
                expected = (
                    instant == 1.7
                    or (instant == 1 and cond != "P3")
                    or (instant == 2.4 and cond == "P3")
                )
                self.assertEqual(changed, expected, (task, instant, cond))

    def test_six_positive_controls_and_hold_reset(self):
        for task, spec in TASKS.items():
            j = Judge(task)
            for _ in range(120):
                j.sample({"Target|leftPad": 1, "Target|rightPad": 1})
            for _ in range(HOLD - 1):
                self.assertFalse(j.tick(spec.goal, 0, 0, on_shelf=True))
            self.assertFalse(j.tick(spec.goal - 0.00001, 0, 0))
            self.assertEqual(j.hold, 0)
            for i in range(HOLD):
                self.assertEqual(j.tick(spec.goal, 0, 0, on_shelf=True), i == HOLD - 1)
            self.assertFalse(j.tick(spec.goal, 0.003, 0))

    def test_untouched_never_passes(self):
        for task, spec in TASKS.items():
            j = Judge(task)
            for _ in range(10):
                self.assertFalse(j.tick(spec.goal, 0, 0, on_shelf=True))

    def test_illegal_contact_latches(self):
        j = Judge("I2")
        for f in (0.2, 0, 0.2):
            j.sample({"Housing|leftPad": f, "Target|leftPad": 1})
        self.assertFalse(j.collision)
        j.sample({"Housing|leftPad": 0.2})
        j.sample({})
        self.assertTrue(j.collision)
        for _ in range(10):
            self.assertFalse(j.tick(1, 0, 0))

    def test_unilateral_grasp_and_release(self):
        j = Judge("H1")
        for _ in range(120):
            j.sample({"Target|leftPad": 1})
        self.assertFalse(j.grip)
        for _ in range(120):
            j.sample({"Target|leftPad": 1, "Target|rightPad": 1})
        self.assertTrue(j.grip)
        self.assertFalse(j.tick(0.1, 0, 0, False))
        j.sample({})
        self.assertFalse(j.tick(0.1, 0, 0))
        self.assertEqual(j.hold, 0)

    def test_direction(self):
        delta = (0.2, 0, -0.003)
        self.assertEqual(progress("H3", delta, None), 0.003)
        self.assertEqual(progress("I1", delta, None), 0.2)
        self.assertEqual(progress("I3", delta, None), -0.003)
        self.assertAlmostEqual(
            progress("I2", delta, np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])),
            -math.pi / 2,
        )

    def test_metrics(self):
        rows = [
            dict(
                task="H3",
                condition=p,
                success=ok,
                collision=not ok,
                time_s=i,
                path_m=0.1,
            )
            for i, (p, ok) in enumerate([("P1", True), ("P2", False), ("P3", True)], 1)
        ]
        m = metrics(rows)["H3"]
        self.assertIsNone(m["GSR_pct"])
        self.assertIsNone(m["CSR_pct"])
        self.assertEqual(m["Worst_SR_pct"], 0)
        self.assertEqual(m["Time_s"], 2)
        self.assertAlmostEqual(m["SR_pct"], 200 / 3)

    def test_washer_must_be_supported(self):
        j = Judge("I1")
        j.sample({"Target|leftPad": 0.1})
        for _ in range(10):
            self.assertFalse(j.tick(0.16, 0, 0))
        self.assertEqual(j.hold, 0)

    def test_button_cannot_coast(self):
        j = Judge("H3")
        j.sample({"Target|leftPad": 0.1})
        j.sample({})
        for _ in range(10):
            self.assertFalse(j.tick(0.003, 0, 0))

    def test_malformed_campaign(self):
        for cases in ([], [1, 1], [0]):
            with self.assertRaises(ValueError):
                plans(CFG, TASKS, 2, cases)

    def test_world_y_offset_regression(self):
        # Equal radial offset magnitudes cancel the base yaw term when differenced.
        for t in ("H1", "H2", "I3"):

            def command(dy):
                return reference(t, 1.8, {"kind": "P3", "world": [0, dy, 0]})

            pos, neg = command(0.001), command(-0.001)
            self.assertAlmostEqual(
                pos[0] - neg[0], 2 * math.atan2(0.001, 0.48), places=7
            )
            self.assertAlmostEqual(pos[5] - neg[5], pos[0] - neg[0], places=7)

    def test_sensor_payload_is_detached(self):
        from .vision import RGBD
        from types import SimpleNamespace

        camera = RGBD.__new__(RGBD)
        data = np.full((480, 640, 4), 127, dtype=np.uint8)
        depth = np.ones((480, 640), dtype=np.float32)
        camera.first = True
        camera.rgb = SimpleNamespace(get_data=lambda: data)
        camera.depth = SimpleNamespace(get_data=lambda: depth)
        obs = camera.observe(
            SimpleNamespace(render=lambda: None),
            "instruction",
            SimpleNamespace(get_joint_positions=lambda: np.zeros(8)),
        )
        data.fill(0)
        depth.fill(0)
        self.assertEqual(obs.rgb[0], 127)
        self.assertEqual(np.frombuffer(obs.depth_m, dtype="<f4")[0], 1.0)
        self.assertEqual(obs.size, (480, 640))
        self.assertFalse(hasattr(obs, "target"))
