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


def program(c, disturbance=None, checkpoints=None, *, waypoints, turn=0):
    states = waypoints
    start = np.array(states[0])
    stride = c["hz"] // c["control_hz"]
    plan = []
    if checkpoints is not None:
        for idx, name in [(2, "grasp"), (8, "align")]:
            x, z, _ = states[idx]
            checkpoints[sum(round(c["hz"] * s) for s in c["phases_s"][:idx])] = (
                name,
                [float(x), 0, float(z + c["nominal"][0][2])],
            )
    for phase, (duration, target) in enumerate(zip(c["phases_s"], states[1:]), 1):
        n = round(c["hz"] * duration)
        # Interpolate in Cartesian space at the registered command frequency.
        for i in range(0, n, stride):
            u = min((i + stride) / n, 1.0)
            xyz = start + (np.array(target) - start) * u * u * (3 - 2 * u)
            q = pose(*xyz)
            if disturbance:
                # Inject at the command boundary AFTER nominal planning.
                def active(k):
                    return k >= 6 if disturbance["kind"] == "P3" else 1 <= k <= 4

                w = active(phase - 1) + (active(phase) - active(phase - 1)) * u * u * (
                    3 - 2 * u
                )
                dx, dy, dz = w * np.array(disturbance["world"])
                if disturbance["kind"] == "P2":
                    if abs(dx) + abs(dy) > 1e-10:
                        raise ValueError(
                            "vertical SR5 adapter supports only world-Z rotation"
                        )
                    q[5] -= dz
                elif w:
                    x, z, gap = xyz
                    q = pose(np.hypot(x + dx, dy), z + dz, gap)
                    q[[0, 5]] += np.arctan2(dy, x + dx)
            if turn and phase >= 9:
                q[5] -= turn * (u * u * (3 - 2 * u) if phase == 9 else 1)
            plan.append(q)
        start = np.array(target)
    return pose(*states[0]), plan
