"""Trusted sensor adapter -> detached public data -> policy -> validated joints."""

from dataclasses import dataclass
from math import isfinite
from typing import Protocol
from .scoring import Outcome


@dataclass(frozen=True, slots=True)
class Observation:
    instruction: str
    joints: tuple[float, ...]
    rgb: bytes | None = None  # packed uint8 RGB
    size: tuple[int, int] | None = None  # height,width
    depth_m: bytes | None = None  # packed little-endian float32
    wrench: tuple[float, ...] | None = None

    def __post_init__(self):
        if type(self.instruction) != str or not self.instruction:
            raise ValueError("instruction")
        vector(self.joints)
        if self.wrench is not None:
            vector(self.wrench, 6)
        if self.rgb is None:
            if self.size is not None or self.depth_m is not None:
                raise ValueError("missing RGB")
        else:
            if (
                type(self.size) != tuple
                or len(self.size) != 2
                or not all(type(x) == int and x > 0 for x in self.size)
            ):
                raise ValueError("size")
            n = self.size[0] * self.size[1]
            if type(self.rgb) != bytes or len(self.rgb) != 3 * n:
                raise ValueError("RGB")
            if self.depth_m is not None and (
                type(self.depth_m) != bytes or len(self.depth_m) != 4 * n
            ):
                raise ValueError("depth")


def vector(values, n=None):
    if (
        type(values) != tuple
        or not values
        or (n is not None and len(values) != n)
        or not all(type(x) in (float, int) and isfinite(x) for x in values)
    ):
        raise ValueError("invalid numeric vector")


@dataclass(frozen=True, slots=True)
class Action:
    joint_targets: tuple[float, ...]


class Agent(Protocol):
    def reset(self) -> None: ...
    def act(self, obs: Observation) -> Action: ...


class Environment(Protocol):
    max_actions: int
    limits: tuple[tuple[float, float], ...]

    def observe(self) -> Observation: ...
    def step(self, action: Action) -> bool: ...
    def finish(self, reason: str) -> tuple[Outcome, dict]: ...


def rollout(agent: Agent, env: Environment):
    """The environment owns physics, trajectory logging, Trial and the simulation clock."""
    if (
        env.max_actions <= 0
        or not env.limits
        or any(not isfinite(lo) or not isfinite(hi) or lo > hi for lo, hi in env.limits)
    ):
        raise ValueError("invalid environment limits")
    try:
        agent.reset()
    except Exception:
        return env.finish("crash")
    for _ in range(env.max_actions):
        obs = env.observe()
        if type(obs) is not Observation or len(obs.joints) != len(env.limits):
            raise ValueError("untrusted observation schema")
        try:
            action = bounded_action(agent, obs, env.limits)
        except Exception:
            return env.finish("crash")
        if env.step(action):
            return env.finish("done")
    return env.finish("timeout")


def bounded_action(agent, obs, limits):
    if type(obs) is not Observation or len(obs.joints) != len(limits):
        raise ValueError("untrusted input")
    action = agent.act(obs)
    if type(action) is not Action:
        raise ValueError("action schema")
    vector(action.joint_targets, len(limits))
    if any(not lo <= x <= hi for x, (lo, hi) in zip(action.joint_targets, limits)):
        raise ValueError("limits")
    return action
