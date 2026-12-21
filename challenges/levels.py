"""Run independent batches of physical household and industrial trials."""

import argparse, json, sys
from pathlib import Path
from .protocol import TASKS, plans, metrics


def save(path, data):
    path.write_text(
        json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--level", type=int, choices=[1, 2, 3], required=True)
    p.add_argument("--tasks", nargs="+", choices=list(TASKS), default=list(TASKS))
    p.add_argument("--cases", type=int, nargs="+", default=[1])
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--agent")
    p.add_argument("--gui", action="store_true")
    p.add_argument("--seed", type=int, default=3107)
    a = p.parse_args()
    if bool(a.agent) != (a.level == 3):
        p.error("Provide --agent module:factory only for Level 3 (required)")
    if len(set(a.tasks)) != len(a.tasks):
        p.error("duplicate tasks")
    c = json.loads(
        (
            Path(__file__).resolve().parents[1] / "tool_eval/configs/bench.json"
        ).read_text()
    )
    c["timing"]["goal_s"] = 0.3
    c.update(
        access_probe=True,
        challenge_level=a.level,
        seed=a.seed,
        deck=0.24,
        fixture_x=0.48,
        jitter_m=0.0,
        control_hz=20,
    )
    batch = plans(c, a.tasks, a.level, a.cases)
    folder = a.out.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    save(
        folder / "plan.json", dict(level=a.level, agent=a.agent, config=c, trials=batch)
    )
    sys.argv = sys.argv[:1]
    from isaacsim import SimulationApp

    app = SimulationApp(dict(headless=not a.gui, multi_gpu=False))
    try:
        from .runtime import run

        rows = []
        for key, noise in batch:
            task, _, condition, case = key
            print("BEGIN", key, flush=True)
            conf = dict(
                c,
                name=task,
                depth=TASKS[task].depth,
                cell=dict(kind=task, direction=[0, 0, 1]),
            )
            with (folder / f"{task}-{condition}-{case}.jsonl").open("x") as f:
                row = run(app, conf, a.agent, noise, f, a.gui)
            row.update(
                task=task, case=case, condition=condition, level=a.level, noise=noise
            )
            print("END", row, flush=True)
            rows.append(row)
            save(folder / "results.json", rows)
        save(folder / "summary.json", metrics(rows))
    except BaseException:
        import traceback

        traceback.print_exc()
        sys.stderr.flush()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
