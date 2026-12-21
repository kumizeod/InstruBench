"""Public centrifuge Level 3 observation format."""

from dataclasses import dataclass

WIDTH, HEIGHT = 640, 360


@dataclass(frozen=True, slots=True)
class Frame:
    rgb: bytes
    depth_m: bytes

    def __post_init__(self):
        for value, channels in ((self.rgb, 3), (self.depth_m, 4)):
            if type(value) is not bytes or len(value) != WIDTH * HEIGHT * channels:
                raise ValueError("invalid RGB-D frame")


@dataclass(frozen=True, slots=True)
class Observation:
    overhead: Frame
    side: Frame
    wrist: Frame

    def __post_init__(self):
        for view in (self.overhead, self.side, self.wrist):
            if type(view) is not Frame:
                raise ValueError("three RGB-D frames required")
