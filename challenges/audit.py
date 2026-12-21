"""Check paired runs and measure achieved offsets before contact."""

import json
from pathlib import Path
from argparse import ArgumentParser
import numpy as np
from .protocol import metrics, reference, HZ, RATE, HOLD, TASKS, plans


def read(folder, level):
    cfg = json.loads((folder / "plan.json").read_text())
    rows = json.loads((folder / "results.json").read_text())
    tasks = sorted({key[0] for key, _ in cfg["trials"]})
    cases = sorted({int(key[3]) for key, _ in cfg["trials"]})
    if not tasks or not set(tasks) <= TASKS.keys():
        raise ValueError("empty or unknown tasks")
    plan = plans(cfg["config"], tasks, level, cases)
    expected = {key: noise for key, noise in plan}
    if (
        cfg["level"] != level
        or expected != {tuple(key): noise for key, noise in cfg["trials"]}
        or len(rows) != len(plan)
        or len(cfg["trials"]) != len(plan)
    ):
        raise ValueError("incomplete or invalid plan")
    traces = {}
    for row in rows:
        task, cond, case = row["task"], row["condition"], row["case"]
        key = (task, "bare", cond, case)
        if row["level"] != level or expected.pop(key) != row["noise"]:
            raise ValueError(key)
        path = folder / f"{task}-{cond}-{case}.jsonl"
        trace = [json.loads(line) for line in path.read_text().splitlines()]
        for i, v in enumerate(trace, 1):
            if not np.allclose(
                v["command"], reference(task, i / RATE, row["noise"]), rtol=0, atol=1e-8
            ):
                raise ValueError(f"wrong command {path} step {i}")
            if (i < len(trace) and v["step"] != i * HZ // RATE) or not (
                i - 1
            ) * HZ // RATE < v["step"] <= i * HZ // RATE:
                raise ValueError(f"invalid time {path}")
        if not trace:
            raise ValueError(f"empty trace {path}")
        last = trace[-1]
        if (
            last["step"] / HZ != row["time_s"]
            or last["collision"] != row["collision"]
            or last["grip"] != row["grip"]
            or (last["hold"] >= HOLD) != row["success"]
        ):
            raise ValueError(f"bad terminal row {path}")
        traces[task, case, cond] = (row, trace)
    if json.loads((folder / "summary.json").read_text()) != metrics(rows):
        raise ValueError("summary does not match results")
    return traces


def audit(nominal, robust):
    configs = []
    for directory in (nominal, robust):
        c = json.loads((directory / "plan.json").read_text())["config"]
        c.pop("challenge_level")
        configs.append(c)
    if configs[0] != configs[1]:
        raise ValueError("mismatched batch settings")
    standard = read(nominal, 1)
    variants = read(robust, 2)
    offsets = []
    for (task, case, _), (_, a) in standard.items():
        for kind in ("P1", "P2", "P3"):
            row, b = variants.pop((task, case, kind))
            # Check X and wrist during alignment, Y during final entry.
            j = 32 if kind == "P3" else 19
            field, index = {"P1": ("tcp", 0), "P2": ("joints", 5), "P3": ("tcp", 1)}[
                kind
            ]
            if min(len(a), len(b)) <= j:
                raise ValueError(f"missing checkpoint {task} {case} {kind}")
            delta = b[j][field][index] - a[j][field][index]
            if kind == "P2":
                delta = -delta
            desired = sum(row["noise"]["world"])
            if (
                not np.isfinite(delta)
                or delta * desired <= 0
                or abs(delta) < abs(desired) * 0.5
            ):
                raise ValueError(
                    f"missing or reversed perturbation {task} {case} {kind}"
                )
            offsets.append(
                dict(
                    task=task,
                    case=case,
                    kind=kind,
                    unit=row["noise"]["unit"],
                    nominal_amplitude=desired,
                    measured=delta,
                    time_s=(j + 1) / RATE,
                )
            )
    if variants:
        raise ValueError("unpaired cases")
    return offsets


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("nominal", type=Path)
    parser.add_argument("robust", type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.nominal, args.robust), indent=2))
