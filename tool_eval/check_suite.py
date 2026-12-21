"""Independent access probes and paired physical trace checks."""

import json, sys
from pathlib import Path
from .audit_levels import audit
from .domains import SPECS
from .scoring import read


def check_probe(folder, task):
    c = json.loads((folder / "config.json").read_text())
    event = json.loads((folder / "events.jsonl").read_text())
    if event["key"] != [task, "bare", "standard", "01"]:
        raise ValueError("bad probe")
    tag = "-".join(event["key"])
    initial = json.loads(
        (folder / "trajectories" / (tag + ".initial.json")).read_text()
    )
    if "Tool" in initial["poses"]:
        raise ValueError("probe included tool")
    peak = 0.0
    blocked = False
    streak = {}
    with (folder / "trajectories" / (tag + ".jsonl")).open() as f:
        for step, line in enumerate(f, 1):
            s = json.loads(line)
            forces = s["forces"]
            if (
                s["step"] != step
                or not c["witness_n"][0]
                < forces.get("Table|Witness", 0)
                < c["witness_n"][1]
            ):
                raise ValueError("invalid bare telemetry")
            if any(
                forces.get(name, 0) > 0
                for name in ("Target|leftPad", "Target|rightPad", "Target|arm")
            ):
                raise ValueError("bare target contact")
            peak = max(s["progress"], peak)
            for pad in ["Housing|leftPad", "Housing|rightPad"]:
                streak[pad] = (
                    streak.get(pad, 0) + 1
                    if forces.get(pad, 0) >= c["timing"]["force_n"]
                    else 0
                )
                blocked |= streak[pad] >= c["timing"]["contact_steps"]
    if (
        not blocked
        or peak >= c["cell"]["goal"]
        or event["touched"]
        or step != event["steps"]
    ):
        raise ValueError("inconclusive guard probe " + task)
    return dict(
        blocked=True, peak=peak, steps=step, events=[x["pair"] for x in event["events"]]
    )


def check(root, probes):
    out = {}
    for task in SPECS:
        folder = root / task
        bare = check_probe(probes / task / "bare", task)
        observations = audit(folder / "L2", folder / "L1")
        if len(observations) != 3 or any(
            row["projection"] <= 0 for row in observations
        ):
            raise ValueError("perturbation not reproduced")
        levels = {}
        for group in ("L1", "L2"):
            run = folder / group
            outcomes = read(run / "log.csv")
            data = {}
            for line in (run / "events.jsonl").read_text().splitlines():
                event = json.loads(line)
                key = tuple(event["key"])
                trial = outcomes[key]
                if trial.success and (
                    not event["touched"]
                    or not event["clear_step"]
                    or event["peak"] < SPECS[task]["goal"]
                ):
                    raise ValueError("missing interaction")
                data[key[2]] = dict(
                    success=trial.success,
                    grip=trial.grip,
                    collision=trial.collision,
                    peak=event["peak"],
                    reason=event["reason"],
                    time_s=trial.time_s,
                    path_m=trial.path_m,
                )
            levels[group] = data
        out[task] = dict(bare=bare, **levels, perturbations=observations)
    return out


if __name__ == "__main__":
    root = Path(sys.argv[1])
    print(
        json.dumps(
            check(root, Path(sys.argv[2]) if len(sys.argv) > 2 else root), indent=2
        )
    )
