"""Minimal custom policy for --task insert remove, with access to privileged state."""

import numpy as np


def act(obs):
    axis = np.asarray(obs["axis"])
    origin = np.asarray(obs["origin_mm"])
    if obs["task"] == "remove":
        return {"move_mm": (origin + 76 * axis).tolist()}
    if not obs["held"]:
        return {}
    if obs["axial_mm"] > 65 and obs["radial_mm"] > 0.30:
        return {"move_mm": (origin + obs["start_distance_mm"] * axis).tolist()}
    end = origin + 1 * axis
    if np.linalg.norm(end - obs["xyz_mm"]) < 0.45:
        return {"release": True}
    return {"move_mm": end.tolist()}
