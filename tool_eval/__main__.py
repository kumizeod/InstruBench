import argparse
import csv
from pathlib import Path

from .scoring import KEY, LOG, Outcome, evaluate, read, save

METRICS = (
    ("GSR", "GSR_pct", "%"), ("CSR", "CSR_pct", "%"), ("SR", "SR_pct", "%"),
    ("Worst SR", "Worst_SR_pct", "%"), ("Time", "Time_s", "s"),
    ("Path Length", "Path_m", "m"), ("Collision Rate", "CR_pct", "%"),
)


def render(report):
    bar = "─" * 30
    lines = [f"{report['task']} / {report['tool']}", "Tool Evaluation Result", bar]
    for name, key, unit in METRICS:
        v = report[key]
        value = f"{v:.2f} {unit}" if v is not None else "N/A"
        lines.append(f"{name:<16}{value:>10}")
    lines += [bar, f"N={report['N']}  G={report['held']}  S={report['success']}  "
              f"H={report['collision_trials']}  common={report['common_n']}/{report['N']}"]
    return "\n".join(lines)


def synthetic():
    """Deterministic regression fixture, never used by the score command."""
    data = {}
    for condition, limit in zip(("empty", "left", "right", "both"), (18, 17, 16, 15)):
        for i in range(1, 21):
            key = ("T03-out", "synthetic", condition, f"{i:02}")
            offset = 2 * i - limit - 1
            data[key] = Outcome(i != 20, i <= limit or i == 19, i == 19, False,
                                "ok" if i <= limit or i == 19 else "timeout",
                                12.4 + offset / 10 if i <= limit else 20, .48 + offset / 100)
    return data


def main():
    import sys
    if sys.argv[1:2]==["run"]:
        from .levels import main as run
        return run(sys.argv[2:])
    parser = argparse.ArgumentParser(description="InstruBench paired tool scoring")
    commands = parser.add_subparsers(dest="command", required=True)
    demo = commands.add_parser("demo", help="synthetic fixture only")
    demo.add_argument("--export", type=Path, help="new directory for plan, logs and results")
    score = commands.add_parser("score")
    score.add_argument("plan", type=Path)
    score.add_argument("log", type=Path)
    score.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        if args.command == "demo":
            print("SYNTHETIC DATA")
            data = synthetic()
            plan = dict.fromkeys(data)
            output = None
            if args.export:
                args.export.mkdir(parents=True)
                save(args.export / "plan.csv", KEY, (dict(zip(KEY, k)) for k in plan))
                save(args.export / "log.csv", LOG, (r.row(k) for k, r in data.items()))
                output = args.export / "results.csv"
        else:
            plan, data = read(args.plan, plan=True), read(args.log)
            output = args.output
        reports = evaluate(plan, data)
        if output:
            save(output, reports[0].keys(), reports)
        for report in reports:
            print(render(report))
    except (ValueError, OSError, csv.Error) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
