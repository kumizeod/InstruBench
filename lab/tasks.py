"""InstruBench v0.1 task definitions. Distances mm, angles degrees unless named turns."""

import math
import random
import numpy as np

TASKS = {
    "door": ("ct", "点击开门键，保持解锁门缝", 40),
    "lid": ("ct", "逆时针旋松转子盖至行程末端", 100),
    "insert": ("ct", "沿槽轴插入并释放离心管", 60),
    "remove": ("ct", "从孔中取出离心管并保持悬空", 60),
    "stage": ("mi", "转动上下旋钮使载物台到达目标", 60),
    "plate": ("mi", "将六孔板放入载物台沉槽", 60),
    "pan": ("bce", "打开右侧门，从外部桌面拾取木块并放到秤盘上", 180),
}
ASSETS = {
    "ct": "../../instruments/ct-g165r/Final.usda",
    "mi": "mi/controls.usda",
    "bce": "bce/test1.usda",
}
HOLD = 6


def setup(task, seed):
    r = random.Random(seed)

    def sign():
        return r.choice([-1, 1])

    if task == "stage":
        return dict(goal_mm=[sign() * r.randint(6, 17), sign() * r.randint(5, 14)])
    if task == "remove":
        return dict(slot=1 + seed % 12)
    if task == "insert":
        slot = 1 + seed % 12
        return dict(
            slot=slot,
            start_distance_mm=r.randint(77, 87),
            offset_mm=sign() * r.uniform(4, 8),
        )
    if task == "pan":
        return dict(
            start_mm=[r.uniform(180, 200), r.uniform(40, 58), 10],
            goal_mm=[0, 49, 105],
        )
    if task == "plate":
        return dict(
            start_mm=[sign() * r.uniform(4, 9), -32 + sign() * r.uniform(2, 5), 306.6],
            goal_mm=[0, -32, 286.6],
        )
    return dict(goal_turns=3.5) if task == "lid" else dict(row="bottom", column=4)


def score(t, o):
    """Final state predicate, with diagnostic reasons. Requires HOLD consecutive samples."""
    if t == "door":
        c = {
            "key": o["clicked"] == 4,
            "unlatched": o["state"] == "Released",
            "gap": 1.5 <= o["angle_deg"] <= 1.8,
        }
    elif t == "lid":
        c = {
            "turned": abs(o["turns"] - 3.5) < 0.005,
            "lifted": abs(o["lift_mm"] - 7) < 0.05,
            "lead": o["lead_error_mm"] < 0.05,
        }
    elif t == "stage":
        c = {
            "both_knobs": min(map(abs, o["knobs_deg"])) > 10,
            "xy": max(abs(a - b) for a, b in zip(o["xy_mm"], o["goal_mm"])) < 0.25,
        }
    else:
        c = {"still": o["speed_mm_s"] < 2 and o["spin_deg_s"] < 3}
        if t == "remove":
            c.update(
                grasped=o["held"],
                clear=o["axial_mm"] > 64 and o["bottom_mm"] > 223,
                isolated=not o["contacts"],
            )
        else:
            c.update(released=not o["held"], supported=o["supported"])
            if t == "insert":
                c.update(
                    depth=abs(o["axial_mm"]) < 1,
                    center=o["radial_mm"] < 0.8,
                    aligned=o["tilt_deg"] < 2,
                )
            elif t == "plate":
                c.update(
                    seated=abs(o["delta_mm"][2]) < 0.2,
                    center=max(map(abs, o["delta_mm"][:2])) < 1,
                    level=o["tilt_deg"] < 0.3,
                    yaw=abs(o["yaw_deg"]) < 0.8,
                )
            else:
                c.update(
                    picked_outside=o.get("picked_outside", False),
                    entered=o.get("entered", False),
                    pan_only=all("/weighing_pan/" in path for path in o["contacts"]),
                    height=abs(o["delta_mm"][2]) < 0.5,
                    center=math.hypot(*o["delta_mm"][:2]) < 15,
                    level=o["tilt_deg"] < 2,
                )
    return [k for k, v in c.items() if not v]


def expert(o):
    t = o["task"]
    if t == "door":
        return {"click": 4} if o["clicked"] == 0 else {}
    if t == "lid":
        return {"turns": 3.5}
    if t == "stage":
        return {"knobs_deg": [o["goal_mm"][0] * 6, o["goal_mm"][1] * 7.5]}
    if t == "remove":
        return {"move_mm": o["goal_mm"]}
    if t == "pan":
        if o["doors_mm"]["right_door_slide"] < 137.5:
            return {"open_right": True}
        return carry_block(o)
    if not o["held"]:
        return {}
    target = np.array(o["goal_mm"], dtype=float)
    if t == "insert":
        if o["radial_mm"] > 0.3 and o["axial_mm"] > 65:
            return {
                "move_mm": (
                    target + np.array(o["axis"]) * o["start_distance_mm"]
                ).tolist()
            }
        target += np.array(o["axis"]) * 6
    elif abs(o["delta_mm"][0]) > 0.4 or abs(o["delta_mm"][1]) > 0.4:
        target[2] = o["start_mm"][2]
    else:
        target[2] += 5
    if np.linalg.norm(target - o["xyz_mm"]) < 0.45:
        return {"release": True}
    return {"move_mm": target.tolist()}


def carry_block(o):
    if not o["picked_outside"]:
        return {"grasp": True}
    if not o["held"]:
        return {}
    x, y, z = o["xyz_mm"]
    if x > 155 and z < 154.5:
        return {"move_mm": [o["start_mm"][0], 49, 155]}
    if abs(x) > 0.4 or abs(y - 49) > 0.4:
        return {"move_mm": [0, 49, 155]}
    if z > 110.4:
        return {"move_mm": [0, 49, 110]}
    return {"release": True}


def negative(o):
    t = o["task"]
    if t == "door":
        return {"click": 3}
    if t == "lid":
        return {"turns": 2}
    if t == "insert":
        return {
            "move_mm": (np.array(o["origin_mm"]) + 8 * np.array(o["axis"])).tolist()
        }
    if t == "stage":
        return {"knobs_deg": [o["goal_mm"][0] * 6, 0]}
    if t == "remove":
        return {
            "move_mm": (np.array(o["origin_mm"]) + 30 * np.array(o["axis"])).tolist()
        }
    if t == "pan":
        # Same transfer commands, without opening the glass door.
        return carry_block(o)
    if t == "plate" and o["held"]:
        return {"release": True}
    return {}
