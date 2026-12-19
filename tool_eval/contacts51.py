"""Post-solver normal impulses. No synthetic zeros on a silent physics stream."""

from collections import defaultdict
from itertools import combinations_with_replacement
from math import hypot, isfinite
from pxr import PhysicsSchemaTools as PT
from omni.physx import get_physx_simulation_interface


def classify(path):
    if not path.startswith("/World/"):
        raise ValueError(path)
    name = path.split("/")[2]
    if name == "SR5":
        for side in ("left", "right"):
            if "rg75_" + side + "_finger_pad/" in path:
                return side + "Pad"
        return "arm"
    if name == "Instrument":
        return "guide" if "/Rotor/Visual" in path else "machine"
    return "stand" if name.startswith("Stand") else name


def pair(a, b):
    return "|".join(sorted([a, b]))


PADS = ["leftPad", "rightPad"]
ROBOT = PADS + ["arm"]
LAB_NAMES = ROBOT + [
    "Tool",
    "Tube01",
    "left",
    "right",
    "machine",
    "guide",
    "Table",
    "stand",
    "Witness",
]
NAMES = LAB_NAMES + ["Target", "Housing", "Floor"]


def allowed(a, b):
    if a in ROBOT and b in ROBOT:
        return True  # built-in linkage/self contacts
    if a in PADS and b == "Tool":
        return True
    if a == "Tool" and b in ["Tube01", "stand"]:
        return True
    if a in ["Tube01", "left", "right"] and b == "guide":
        return True
    return (a, b) == ("Table", "Witness")


FORBIDDEN = [
    pair(a, b)
    for a, b in combinations_with_replacement(LAB_NAMES, 2)
    if not allowed(a, b)
]


class Contacts:
    def __init__(self, dt, witness_n):
        self.lo, self.hi = witness_n
        self.dt = dt
        self.reset()
        self.sub = get_physx_simulation_interface().subscribe_contact_report_events(
            self.receive
        )

    def reset(self):
        self.forces = defaultdict(float)
        self.error = None
        self.paths = {}

    def receive(self, headers, data):
        try:
            for h in headers:
                if not h.num_contact_data:
                    continue
                paths = [str(PT.intToSdfPath(x)) for x in (h.collider0, h.collider1)]
                a, b = map(classify, paths)
                if a not in NAMES or b not in NAMES:
                    raise ValueError(paths)
                k = pair(a, b)
                for i in range(
                    h.contact_data_offset, h.contact_data_offset + h.num_contact_data
                ):
                    f = hypot(*data[i].impulse) / self.dt
                    if not isfinite(f):
                        raise ValueError(paths)
                    self.forces[k] += f
                self.paths[k] = paths
        except Exception as exc:
            self.error = exc

    def sample(self):
        if self.error:
            raise RuntimeError("contact stream invalid") from self.error
        if not self.lo < self.forces.get(pair("Table", "Witness"), 0) < self.hi:
            raise RuntimeError("missing or invalid reference contact")
        return self.forces
