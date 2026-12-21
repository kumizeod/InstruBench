"""Generate an offline report from saved observations without starting Isaac Sim."""

import json, sys
from pathlib import Path
from statistics import mean
from tasks import TASKS


def summarize(out, results):
    summary = {}
    runs = []
    for policy in dict.fromkeys(r["policy"] for r in results):
        rows = [r for r in results if r["policy"] == policy]
        by_task = {}
        for t in dict.fromkeys(r["task"] for r in rows):
            rr = [r for r in rows if r["task"] == t]
            won = [r for r in rr if r["success"]]
            by_task[t] = dict(
                episodes=len(rr),
                successes=len(won),
                rate=len(won) / len(rr),
                mean_success_seconds=mean(r["steps"] / 20 for r in won)
                if won
                else None,
            )
        summary[policy] = dict(
            macro_success=mean(v["rate"] for v in by_task.values()), tasks=by_task
        )
        print("SCORE", policy, summary[policy]["macro_success"], flush=True)
    for row in results:
        t = row["task"]
        trace = json.loads(
            (out / f"{row['policy']}-{t}-{row['seed']}.json").read_text()
        )
        runs.append(dict(**row, title=TASKS[t][1], trace=trace))
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    data = json.dumps(dict(summary=summary, runs=runs), ensure_ascii=False).replace(
        "<", r"\u003c"
    )
    template = Path(__file__).with_name("report.html").read_text()
    (out / "index.html").write_text(template.replace("/*DATA*/", data))


if __name__ == "__main__":
    root = Path(sys.argv[1])
    summarize(root, json.loads((root / "results.json").read_text()))
