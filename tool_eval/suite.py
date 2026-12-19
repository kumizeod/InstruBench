"""Run independent per-task campaigns with one Kit process."""

import argparse, json, sys
from pathlib import Path
from .domains import SPECS, Bench
from .levels import schedule
from .run import collect_batch, freeze


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--tasks", nargs="+", choices=list(SPECS), default=list(SPECS))
    parser.add_argument(
        "--groups",
        nargs="+",
        choices=["bare", "L1", "L2"],
        default=["bare", "L1", "L2"],
    )
    args = parser.parse_args()
    args.gui = False
    sys.argv = sys.argv[:1]
    from isaacsim import SimulationApp

    app = SimulationApp(dict(headless=True, multi_gpu=False))
    try:
        from isaacsim.core.version import get_version

        version = get_version()
        if not str(version[0]).startswith("5.1."):
            raise RuntimeError(version)
        for group in args.groups:
            for task in args.tasks:
                folder = (args.out / task / group).resolve()
                adapter = Bench(task)
                c = json.loads(adapter.config.read_text())
                adapter.setup(c)
                args.validation = group == "bare"
                c.update(
                    level=2 if group == "L2" else 1,
                    adapter="tool_eval.domains:Bench",
                    agent=None,
                    jitter_m=0.0,
                )
                if args.validation:
                    c["phases_s"] = [0.05] * 5 + [0.2, 0.4, 0.1, 0.1, 0.1]
                samples = schedule(
                    task, ["bare" if args.validation else "key"], c["level"], [1], c
                )
                plan = list(samples)
                freeze(folder, c, plan, args, adapter.assets)
                (folder / "samples.json").write_text(
                    json.dumps(
                        [dict(key=k, planned=v) for k, v in samples.items()], indent=2
                    )
                )

                def run_one(app, c, key, folder, mode, gui):
                    return adapter.run(app, c, key, folder, mode, gui, samples[key])

                collect_batch(
                    app, version, folder, c, plan, ["normal"] * len(plan), args, run_one
                )
                if args.validation:
                    from .check_suite import check_probe

                    (folder / "access.json").write_text(
                        json.dumps(check_probe(folder, task), indent=2)
                    )
    finally:
        app.close()


if __name__ == "__main__":
    main()
