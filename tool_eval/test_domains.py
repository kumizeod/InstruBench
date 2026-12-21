import json, unittest
import numpy as np
from .domains import Bench, SPECS, progress, trajectory
from .levels import schedule


class DomainTests(unittest.TestCase):
    def test_six(self):
        for prefix in ("H", "I"):
            self.assertEqual(sum(t.startswith(prefix) for t in SPECS), 3)
        for task, cell in SPECS.items():
            bench = Bench(task)
            c = json.loads(bench.config.read_text())
            bench.setup(c)
            self.assertLess(c["slot"], 0.012)
            self.assertGreater(c["depth"], 0.016)
            self.assertTrue(
                (
                    bench.config.parent.parent / "hardware" / (cell["kind"] + ".usda")
                ).is_file()
            )
            self.assertEqual(len(schedule(task, ["key"], 2, [1], c)), 3)

    def test_motion(self):
        for a in SPECS.values():
            zero = np.zeros(3)
            self.assertEqual(progress(a, zero, zero, [0, 0, 0, 1]), 0)
            if a.get("turn"):
                q = [0, 0, np.sin(0.5), np.cos(0.5)]
                self.assertAlmostEqual(progress(a, zero, zero, q), 1.0)
                self.assertAlmostEqual(progress(a, zero, zero, -np.array(q)), 1.0)
            else:
                axis = np.array(a["direction"])
                self.assertLess(progress(a, -axis, zero, None), 0)
                self.assertAlmostEqual(progress(a, axis, zero, None), 1.0)

    def test_probe_and_tool(self):
        b = Bench("H07")
        c = json.loads(b.config.read_text())
        b.setup(c)
        _, tool = trajectory(c, None, {}, False)
        _, probe = trajectory(c, None, {}, True)
        self.assertFalse(np.array_equal(probe[-1], tool[-1]))
        self.assertTrue(all(q[6] == 0.001 for q in probe))
