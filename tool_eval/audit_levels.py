"""Replay a campaign and compare its commands and measured errors to a matched L1."""

import json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .replay import replay
from .levels import schedule
from .scoring import read


def audit(folder, baseline):
    def obj(path):
        return json.loads(path.read_text())

    def events(root):
        result = {}
        for line in (root / "events.jsonl").read_text().splitlines():
            row = json.loads(line)
            key = tuple(row["key"])
            if key in result:
                raise ValueError("duplicate event")
            result[key] = row
        return result

    cfg = obj(folder / "config.json")
    ref = obj(baseline / "config.json")
    if ref["level"] != 1 or cfg["level"] != 2 or dict(cfg, level=1) != ref:
        raise ValueError("unmatched L1/L2 settings")
    for root in [baseline, folder]:
        reports = replay(root)
        if reports != obj(root / "results.json")["results"]:
            raise ValueError("results mismatch")
    data = read(folder / "log.csv")
    base = events(baseline)
    rows = events(folder)
    first = next(iter(data))
    samples = schedule(
        first[0],
        sorted({k[1] for k in data}),
        2,
        sorted({int(k[3]) for k in data}),
        cfg,
    )
    if samples != {
        tuple(x["key"]): x["planned"] for x in obj(folder / "samples.json")
    } or set(samples) != set(rows):
        raise ValueError("unpaired cases")
    summary = []

    def trace(root, key):
        with (root / "trajectories" / ("-".join(key) + ".jsonl")).open() as f:
            return [json.loads(line) for line in f]

    for key, e in rows.items():
        task, tool, kind, case = key
        other = (task, tool, "standard", case)
        noise = samples[key]
        if e["planned"] != noise:
            raise ValueError("sample changed")
        phase = "align" if kind == "P3" else "grasp"
        m = e["measured"][phase]
        b = base[other]["measured"][phase]
        steps = trace(folder, key)
        nominal = trace(baseline, other)
        j = m["step"] - 1
        x, y = steps[j], nominal[j]

        def rot(row):
            return Rotation.from_quat(row["gripper_q"])

        delta = (
            (rot(x) * rot(y).inv()).as_rotvec()
            if kind == "P2"
            else np.subtract(x["reference"], y["reference"])
        )
        planned = np.array(noise["world"])
        direction = planned / np.linalg.norm(planned)
        stage = "grasp" if phase == "align" else "align"
        idx = e["measured"][stage]["step"] - 1
        if (
            m["step"] != b["step"]
            or steps[idx]["joint_target"] != nominal[idx]["joint_target"]
        ):
            raise ValueError("unrelated phase changed")
        slip = [s["slip"] for s in steps if s["slip"] is not None]
        result = data[key]
        summary.append(
            dict(
                key=key,
                unit=noise["unit"],
                planned=planned.tolist(),
                actual=delta.tolist(),
                projection=float(delta @ direction),
                initial_offset=e["measured"].get("initial_offset"),
                peak_slip={
                    unit: max(
                        (float(np.linalg.norm(s[unit])) for s in slip), default=None
                    )
                    for unit in ["m", "rad"]
                },
                success=result.success,
                collision=result.collision,
                reason=e["reason"],
                pairs=sorted({ev["pair"] for ev in e["events"]}),
            )
        )
    return summary


if __name__ == "__main__":
    print(json.dumps(audit(Path(sys.argv[1]), Path(sys.argv[2])), indent=2))
