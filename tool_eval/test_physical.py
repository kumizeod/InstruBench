"""Offline invariants for the physical runner. Runs without importing Kit."""

import unittest
from .run import plan_for
from .trial import Trial, Rules
from .isaac51 import forces_n


class RunnerTests(unittest.TestCase):
    def test_plan(self):
        args = (
            ["fork", "wide"],
            ["empty", "left", "right", "both"],
            range(1, 21),
            3107,
        )
        plan = plan_for(*args)
        self.assertEqual(plan, plan_for(*args))
        self.assertEqual(len(set(plan)), 160)
        self.assertEqual(
            {r[2:] for r in plan if r[1] == "fork"},
            {r[2:] for r in plan if r[1] == "wide"},
        )
        with self.assertRaises(ValueError):
            plan_for(["fork", "fork"], ["empty"], [1], 0)

    def test_jump_not_scored(self):
        t = Trial(Rules(0.2, 0.2, 1, 2, max_jump_m=0.005), 0.1, (0, 0, 0), ["x"])
        with self.assertRaises(RuntimeError):
            t.step((1, 1, 1), {"x": 0}, unsupported=False, held=False, goal=False)
        self.assertEqual(t.steps, 0)

    def test_matrix(self):
        class View:
            def get_contact_force_matrix(self, dt):
                return [[(float("nan"), 0, 0)]]

        for dt, count in ((0, 1), (0.01, 0), (0.01, 1), (0.01, 2)):
            with self.assertRaises(ValueError):
                forces_n(View(), dt, count)
