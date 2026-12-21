"""Offline contract tests. Run python -m unittest lab.test_ct_level3 from the root."""

import subprocess
import sys
from types import SimpleNamespace
import unittest
from pathlib import Path

import numpy as np
from .ct_level3 import Frame, Observation, WIDTH, HEIGHT
from .ct_level3.worker import PolicyProcess
from .ct_level3.vision import RGBD


class Probe:
    def reset(self):
        pass

    def act(self, obs):
        assert obs.__slots__ == ("overhead", "side", "wrist")
        assert all(
            view.__slots__ == ("rgb", "depth_m")
            for view in (obs.overhead, obs.side, obs.wrist)
        )
        return {"click": obs.wrist.rgb[0]}


class Contract(unittest.TestCase):
    def test_streams(self):
        camera = RGBD.__new__(RGBD)
        camera.first = True
        camera.streams = []
        buffers = []
        for i in range(3):
            data = np.full((HEIGHT, WIDTH, 4), i + 1, dtype=np.uint8)
            depth = np.full((HEIGHT, WIDTH), i + 4, dtype=np.float32)
            buffers.extend([data, depth])
            camera.streams.append(
                (
                    None,
                    (
                        SimpleNamespace(get_data=lambda d=data: d),
                        SimpleNamespace(get_data=lambda d=depth: d),
                    ),
                )
            )
        world = SimpleNamespace(render=lambda: None)
        obs = camera.observe(world)
        for buf in buffers:
            buf.fill(0)
        for i, view in enumerate((obs.overhead, obs.side, obs.wrist)):
            self.assertEqual(view.rgb[0], i + 1)
            self.assertEqual(np.frombuffer(view.depth_m, dtype="<f4")[0], i + 4)
        with self.assertRaises(RuntimeError):
            camera.observe(world)
        policy = PolicyProcess("lab.test_ct_level3:Probe")
        try:
            policy.reset()
            self.assertEqual(policy.act(obs), {"click": 3})
            with self.assertRaises(ValueError):
                policy.act({"seed": 1})
        finally:
            policy.close()

    def test_schema(self):
        frame = Frame(bytes(WIDTH * HEIGHT * 3), bytes(WIDTH * HEIGHT * 4))
        for key in (
            "instruction",
            "joints",
            "wrench",
            "target",
            "contacts",
            "state",
            "seed",
            "task",
            "reward",
        ):
            with self.assertRaises(TypeError):
                Observation(frame, frame, frame, **{key: 1})
        with self.assertRaises(ValueError):
            Observation(frame, frame, None)
        with self.assertRaises(ValueError):
            Frame(frame.rgb, b"")

    def test_scope(self):
        cmd = [sys.executable, str(Path(__file__).with_name("benchmark.py")), "--list"]

        def tasks(args):
            return [
                line.split()[0]
                for line in subprocess.check_output(args, text=True).splitlines()
            ]

        self.assertEqual(len(tasks(cmd)), 7)
        visual = cmd + ["--level", "3", "--agent", "module:Policy"]
        self.assertEqual(tasks(visual), ["door", "lid", "insert", "remove"])
        for extra in (["--task", "pan"], ["--task", "stage"], ["--policy", "expert"]):
            self.assertEqual(
                subprocess.run(visual + extra, capture_output=True).returncode, 2
            )
