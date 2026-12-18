"""Recompute window, contact, path, clock and seven metrics from per-step observations."""

import json, sys, math
from pathlib import Path
from .trial import Trial, Rules
from .scoring import read, evaluate


def replay(folder):
    cfg = json.loads((folder / "config.json").read_text())
    plan = read(folder / "plan.csv", plan=True)
    data = read(folder / "log.csv")
    audit = {
        tuple(ev["key"]): ev
        for ev in map(json.loads, (folder / "events.jsonl").read_text().splitlines())
    }
    if set(audit) != set(plan) or set(data) != set(plan):
        raise ValueError("incomplete telemetry")
    for key in plan:
        verify_trial(folder, cfg, key, audit[key], data)
    return evaluate(plan, data)


def verify_trial(folder, cfg, key, meta, data):
    tag = "-".join(key)
    root = folder / "trajectories"
    init = json.loads((root / f"{tag}.initial.json").read_text())
    t = Trial(
        Rules(**cfg["timing"], max_jump_m=cfg["max_jump_m"]),
        meta["dt"],
        init["poses"]["gripper"][0],
        meta["forbidden"],
    )
    with (root / f"{tag}.jsonl").open() as file:
        for step, line in enumerate(file, 1):
            r = json.loads(line)
            f = r["forces"]
            if r["step"] != step or not math.isclose(r["time_s"], step * t.dt):
                raise ValueError("discontinuous trajectory")
            lo, hi = cfg["witness_n"]
            if not lo < f.get("Table|Witness", 0) < hi:
                raise ValueError("invalid sensor")
            t.step(
                r["reference"],
                {k: f.get(k, 0.0) for k in t.streak},
                **{k: r[k] for k in ["unsupported", "held", "goal", "violation"]},
            )
    if t.result is None and data[key].status in ("abort", "crash"):
        t.finish(data[key].status)
    if t.result != data[key]:
        raise ValueError((key, t.result, data[key]))
    if t.steps != meta["steps"] or t.events != [
        {k: v for k, v in event.items() if k != "colliders"} for event in meta["events"]
    ]:
        raise ValueError(f"event mismatch for {key}")


if __name__ == "__main__":
    print(json.dumps(replay(Path(sys.argv[1])), indent=2))
