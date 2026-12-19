"""Command-line runner for paired physical development trials."""

import argparse, csv, hashlib, json, random, sys, subprocess, platform, traceback
from pathlib import Path
from datetime import datetime, timezone
from .scoring import KEY, LOG, evaluate, read, save
from .__main__ import render, METRICS

ROOT = Path(__file__).resolve().parents[1]
CONDITIONS = ("empty", "left", "right", "both")


def plan_for(tools, conditions, ids, seed):
    if len(set(tools)) != len(tools) or len(set(ids)) != len(ids):
        raise ValueError("duplicate tools or cases")
    plan = [
        ("T03-out", t, c, f"{i:02}") for t in tools for c in conditions for i in ids
    ]
    random.Random(seed).shuffle(plan)
    return plan


def parse():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--config", type=Path, default=Path(__file__).parent / "configs/t03.json"
    )
    p.add_argument("--task", choices=["T03-out"], default="T03-out")
    g = p.add_mutually_exclusive_group()
    g.add_argument("--tool", default="fork")
    g.add_argument("--tools", nargs="+")
    g = p.add_mutually_exclusive_group()
    g.add_argument("--all-conditions", action="store_true")
    g.add_argument("--condition", choices=CONDITIONS, default="both")
    g = p.add_mutually_exclusive_group()
    g.add_argument("--num-trials", type=int)
    g.add_argument("--case-id", type=int, default=1)
    g = p.add_mutually_exclusive_group()
    g.add_argument("--gui", action="store_true")
    g.add_argument("--headless", action="store_true")
    p.add_argument(
        "--out",
        type=Path,
        default=Path("records") / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ"),
    )
    p.add_argument(
        "--validation", action="store_true", help="separate fault injection exercise"
    )
    args = p.parse_args()
    # Supply newly exposed parameters for older frozen pilot configurations.
    defaults = Path(__file__).parent / "configs/t03.json"
    c = json.loads(defaults.read_text()) | json.loads(args.config.read_text())
    if not set(args.tools or [args.tool]) <= set(c["tools"]):
        p.error("unregistered tool")
    if (args.num_trials if args.num_trials is not None else args.case_id) < 1:
        p.error("cases start at 1")
    return args, c


def results(folder):
    reports = evaluate(read(folder / "plan.csv", plan=True), read(folder / "log.csv"))
    save(folder / "results.csv", reports[0].keys(), reports)
    level = json.loads((folder / "config.json").read_text()).get("level", "legacy")
    (folder / "results.json").write_text(
        json.dumps(dict(level=level, results=reports), indent=2)
    )
    lines = [
        f"# {reports[0]['task']} · {level} · provisional · development only",
        "",
        "| Tool | GSR ↑ | CSR ↑ | SR ↑ | Worst SR ↑ | Time ↓ | Path Length ↓ | Collision Rate ↓ | Common |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for r in reports:
        print(render(r), flush=True)
        if level == 2:
            print(
                "  ".join(
                    f"{k} SR {v:.2f} %"
                    for k, v in json.loads(r["condition_sr_pct"]).items()
                ),
                flush=True,
            )
        values = [
            "N/A" if r[k] is None else f"{r[k]:.4f} {unit}" for _, k, unit in METRICS
        ]
        lines.append(
            "| " + " | ".join([r["tool"], *values, f"{r['common_n']}/{r['N']}"]) + " |"
        )
        if (
            r["held"]
            and abs(r["SR_pct"] / 100 - r["GSR_pct"] / 100 * r["CSR_pct"] / 100) > 1e-12
        ):
            raise ArithmeticError(r)
    for r in reports:
        lines.extend(
            [
                "",
                "```",
                render(r),
                r["condition_counts"],
                "Worst: " + (r["worst_conditions"] or "N/A"),
                "```",
            ]
        )
    (folder / "report.md").write_text("\n".join(lines) + "\n")


def freeze(
    folder, c, plan, args, assets=("robot/sr5_rg75/usd", "instruments/ct-g165r")
):
    folder.mkdir(parents=True)
    (folder / "trajectories").mkdir()
    save(folder / "plan.csv", KEY, (dict(zip(KEY, key)) for key in plan))
    (folder / "config.json").write_text(json.dumps(c, indent=2))
    files = [
        folder / "config.json",
        folder / "plan.csv",
        *(ROOT / "tool_eval").glob("*.py"),
    ]
    for name, spec in c.get("tools", {}).items():
        if isinstance(spec, dict) and "asset" in spec:
            files.append((ROOT / spec["asset"]).resolve(strict=True))
    for rel in assets:
        files.extend(
            p for p in (ROOT / rel).rglob("*") if p.suffix in [".usda", ".usdc", ".usd"]
        )
    sha = {
        str(p.relative_to(ROOT))
        if ROOT in p.parents and p.parent != folder
        else p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in files
    }
    git = subprocess.run(
        ["git", "-C", str(ROOT), "rev-parse", "HEAD"], capture_output=True, text=True
    )
    meta = dict(
        utc=datetime.now(timezone.utc).isoformat(),
        revision=git.stdout.strip() or None,
        sha256=sha,
        python=platform.python_version(),
        gui=args.gui,
        validation=args.validation,
    )
    (folder / "metadata.json").write_text(json.dumps(meta, indent=2))


def main():
    args, c = parse()
    if c["hz"] % c["control_hz"] or c["control_hz"] <= 0 or c["hz"] < 60:
        raise ValueError("invalid frequency")
    if c["t03_slot"] != 4 or c["instrument_yaw_deg"] != -90:
        raise ValueError("fixed slot S04 and yaw required by the calibrated controller")
    folder = args.out.resolve()
    plan = plan_for(
        args.tools or [args.tool],
        CONDITIONS if args.all_conditions else [args.condition],
        range(1, args.num_trials + 1) if args.num_trials else [args.case_id],
        c["seed"],
    )
    modes = ["normal"] * len(plan)
    if args.validation:
        modes = ["spill", "drop", "miss", "partial", "neighbor", "timeout", "sensor"]
        plan = [("T03-out", "fork", "both", f"01-{m}") for m in modes]
    freeze(folder, c, plan, args)
    execute(folder, c, plan, modes, args)


def execute(folder, c, plan, modes, args, episode=None):
    sys.argv = sys.argv[:1]
    from isaacsim import SimulationApp

    app = SimulationApp(
        dict(headless=not args.gui, multi_gpu=False, width=960, height=720)
    )
    try:
        from isaacsim.core.version import get_version

        version = get_version()
        print("ISAAC", version, flush=True)
        if not any(str(v).startswith("5.1.") for v in version):
            raise RuntimeError("Isaac Sim 5.1 required")
        collect_batch(app, version, folder, c, plan, modes, args, episode)
    except Exception:
        traceback.print_exc()
        raise
    finally:
        app.close()


def collect_batch(app, version, folder, c, plan, modes, args, episode):
    (folder / "version.json").write_text(json.dumps(version))
    if episode is None:
        from .episode51 import episode

    with (
        (folder / "log.csv").open("x", newline="") as log,
        (folder / "events.jsonl").open("x") as events,
    ):
        writer = csv.DictWriter(log, fieldnames=LOG)
        writer.writeheader()
        log.flush()
        for key, mode in zip(plan, modes):
            print("BEGIN", key, flush=True)
            try:
                r, event = episode(app, c, key, folder, mode, args.gui)
            except Exception as e:
                event = dict(
                    key=key,
                    mode=mode,
                    status="unscorable",
                    error=str(e),
                    collision=None,
                )
                print("INVALID", event, flush=True)
                events.write(json.dumps(event) + "\n")
                events.flush()
                if mode == "sensor" and "reference contact" in str(e):
                    continue
                raise
            event.update(key=key, success=r.success, status=r.status)
            event.setdefault("reason", None if r.success else r.status)
            print("END", key, r, event["reason"], flush=True)
            events.write(json.dumps(event) + "\n")
            events.flush()
            writer.writerow(r.row(key))
            log.flush()
    if not args.validation:
        results(folder)


if __name__ == "__main__":
    main()
