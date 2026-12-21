"""Sensor-only policy path, separate from the lab's state-based regression API."""

from .vision import RGBD
from .worker import PolicyProcess


class VisualPolicy:
    def __init__(self, env, factory, task):
        self.env = env
        self.camera = RGBD(env.stage, task)
        self.policy = None
        try:
            self.policy = PolicyProcess(factory)
            self.policy.reset()
        except BaseException:
            self.close()
            raise

    def act(self):
        if self.env.held:
            self.camera.virtual_wrist(self.env.target * 0.001)
        return self.policy.act(self.camera.observe(self.env.world))

    def close(self):
        if self.policy is not None:
            self.policy.close()
        self.camera.close()
