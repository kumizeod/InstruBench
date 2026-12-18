import numpy as np
from scipy.optimize import root


def pose(x, z, gap=0.017, wrist=0.0):
    # Vertical tool, wrist offset along local Y. Angles in radians, each jaw in m.
    yaw = -np.arcsin(0.136 / x)

    def error(q):
        a, b = q
        return [
            0.4 * (np.sin(a) + np.sin(b))
            + 0.05 * (np.cos(a) - np.cos(b))
            - x * np.cos(yaw),
            0.328
            + 0.4 * (np.cos(a) + np.cos(b))
            + 0.05 * (np.sin(b) - np.sin(a))
            - 0.29075
            - z,
        ]

    res = root(error, [0, 2])
    if not res.success:
        raise ValueError(res.message)
    a, b = res.x
    return np.array([yaw, a, a - b, 0, b - np.pi, yaw + wrist, gap, gap])


def program(c, mode):
    # Planar vertical wrist IK for the repository SR5, x/z measured at pad centre.
    x, _, z = c["pickup"]
    op, cl = c["open"], c["close"]
    if mode == "miss":
        cl = op
    a = np.array([0.5, np.sqrt(0.75)])
    t = np.array([a[1], -a[0]])
    seat = (
        np.array([c["fixture_x"] - 0.03886, 0.21063])
        + a * c["approach_axial"]
        - t * c["bridge_to_cap"]
        + [-c["shaft_offset"], c["fork_depth"]]
    )
    pre = seat - c["pre_m"] * t
    up = seat + c["lift_m"] * a
    states = [
        (x, z + c["approach_clearance"], op),
        (x, z, op),
        (x, z, cl),
        (x, c["transfer_height"], cl),
        (x, c["transfer_height"], cl),
        (pre[0], c["transfer_height"], cl),
        (*pre, cl),
        (*seat, cl),
        (*seat, cl),
        (*up, cl),
        (*up, cl),
    ]
    if mode == "drop":
        states[4:] = [(x, c["transfer_height"], op)] * 7
    if mode == "partial":
        states[9:] = [(*(seat + 0.03 * a), cl)] * 2
    if mode == "timeout":
        states[5:] = [states[4]] * 6
    start = np.array(states[0])
    stride = c["hz"] // c["control_hz"]
    plan = []
    for duration, target in zip(c["phases_s"], states[1:]):
        n = round(c["hz"] * duration)
        # Interpolate in Cartesian space at the registered command frequency.
        for i in range(0, n, stride):
            u = min((i + stride) / n, 1.0)
            q = pose(*(start + (np.array(target) - start) * u * u * (3 - 2 * u)))
            sec = (len(plan) + 1) * stride / c["hz"]
            if mode == "neighbor":
                # Approach the occupied adjacent slot twice by changing joint 1.
                q[0] += np.interp(
                    sec,
                    [2.8, 3.4, 3.99, 4.18, 4.38, 4.65],
                    [0, 0.029, 0.029, 0.012, 0.038, 0.01],
                )
            if mode == "spill" and sec > 4.74:
                u = min(1, (sec - 4.74) / 0.10)
                q = pose(*(up - 0.080 * t * u * u * (3 - 2 * u)), cl)
            plan.append(q)
        start = np.array(target)
    return pose(*states[0]), plan
