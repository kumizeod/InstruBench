"""T03-out observations and terminal conditions. All coordinates SI."""

from itertools import product
import numpy as np
from scipy.spatial.transform import Rotation
from .trial import t03_out
from .perturb import GripTrace
from .isaac51 import held_by_fingers
from .contacts51 import pair, PADS


def rotation(q):
    return Rotation.from_quat(q[[1, 2, 3, 0]])


def pose(view):
    p, q = view.get_world_poses()
    if (
        p is None
        or q is None
        or p.shape != (1, 3)
        or q.shape != (1, 4)
        or not np.isfinite(p).all()
        or not np.isfinite(q).all()
    ):
        raise RuntimeError("pose unavailable")
    return p[0].astype(float), rotation(q[0])


def envelope(r, z0, z1):
    return np.array(list(product([-r, r], [-r, r], [z0, z1])))


# Two enclosing prisms cover the entire measured cap, barrel and rounded end.
VERTICES = np.vstack(
    [envelope(0.00625, -0.050, 0.0037), envelope(0.00715, 0.0037, 0.005)]
)


class Judge:
    def __init__(self, c, tubes, views):
        self.c = c
        self.tubes = tubes
        self.views = views
        self.origin, self.axis = tubes["Tube01"]
        self.clear = False
        self.lost = False
        self.wrong = False
        self.unsupported = False
        self.touched = False
        self.track = GripTrace(c["nominal"], c["grip"]) if c.get("level") else None

    def read(self, f):
        c = self.c
        gp, g = pose(self.views["gripper"])
        p, r = pose(self.views["Tool"])
        u, v = pose(self.views["Tube01"])
        rel = (g.inv().apply(p - gp), (g.inv() * r).as_quat()[[3, 0, 1, 2]])
        pads = [f.get(pair("Tool", side), 0) for side in PADS]

        stand = f.get(pair("Tool", "stand"), 0)
        if p[2] > c["pickup"][2] + c["support_clearance"]:
            self.unsupported = True
        free = bool(
            self.unsupported and not stand and not f.get(pair("Tool", "Table"), 0)
        )
        extra = {"gripper_q": g.as_quat().tolist()}
        if self.track:
            held, metrics = self.track.read(rel, pads, free)
            extra.update(metrics)
        else:
            held = held_by_fingers(rel, c["nominal"], pads, **c["grip"])
        vertices = v.apply(VERTICES) + u
        clearance = float(np.min((vertices - self.origin) @ self.axis))
        touch = f.get(pair("Tool", "Tube01"), 0)
        other = sum(
            force
            for k, force in f.items()
            if "Tube01" in k.split("|") and "Tool" not in k.split("|")
        )
        self.touched |= touch >= c["tube_min_n"]
        for name, (origin, axis) in self.tubes.items():
            if (
                name != "Tube01"
                and np.linalg.norm(pose(self.views[name])[0] - origin) > c["wrong_m"]
            ):
                self.wrong = True
        controlled = bool(
            held and touch >= c["tube_min_n"] and np.linalg.norm(u - p) < c["reach_m"]
        )
        if clearance >= c["clearance"]:
            self.clear = True
        if self.clear and (clearance < 0 or touch < c["tube_min_n"]):
            self.lost = True
        goal = t03_out(
            vertices,
            self.origin,
            self.axis,
            c["clearance"],
            c["box_lower"],
            c["box_upper"],
            correct_tube=not self.wrong,
            controlled=controlled,
            no_external_support=other == 0,
        )
        signals = dict(
            held=held,
            unsupported=free,
            goal=goal,
            violation=bool(self.wrong or self.lost),
        )
        return (
            gp,
            signals,
            dict(
                **extra,
                tool=p.tolist(),
                tool_q=r.as_quat().tolist(),
                tube=u.tolist(),
                tube_q=v.as_quat().tolist(),
                pads=pads,
                stand=stand,
                tool_target=touch,
                other_target=other,
                clearance=clearance,
                relative=rel[0].tolist(),
                wrong=self.wrong,
                lost=self.lost,
            ),
        )
