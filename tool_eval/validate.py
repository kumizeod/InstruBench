"""Check expected observations against actual pilot and physical fault records."""

import argparse, json, math
from pathlib import Path
from .scoring import read, evaluate
from .replay import replay, verify_trial


def inspect(pilot, validation):
    reports = replay(pilot)
    outcomes = read(pilot / "log.csv")
    plan = read(validation / "plan.csv", plan=True)
    cases = read(validation / "log.csv")
    meta = {
        r["mode"]: r
        for r in map(json.loads, (validation / "events.jsonl").read_text().splitlines())
    }
    if len(meta) != 7 or set(plan) != {tuple(r["key"]) for r in meta.values()}:
        raise ValueError("missing validation trial")

    cfg = json.loads((validation / "config.json").read_text())
    if set(cases) != set(plan) - {tuple(meta["sensor"]["key"])}:
        raise ValueError("expected exactly one unscorable sensor trial")
    for mode, event in meta.items():
        if mode != "sensor":
            verify_trial(validation, cfg, tuple(event["key"]), event, cases)

    def get(mode):
        return cases[tuple(meta[mode]["key"])]

    def steps(mode):
        name = "-".join(meta[mode]["key"])
        with (validation / "trajectories" / f"{name}.jsonl").open() as f:
            return [json.loads(line) for line in f]

    def collision(ev):
        return (
            "left" in ev["pair"].split("|") or "right" in ev["pair"].split("|")
        ) and "Tool" in ev["pair"].split("|")

    hits = meta["neighbor"]["events"]
    checks = {}

    def check(name, expected, observed):
        checks[name] = {
            "expected": expected,
            "observed": observed,
            "pass": expected == observed,
        }

    ref = outcomes["T03-out", "fork", "both", "01"]
    check("stable bilateral grip", True, ref.grip)
    check("normal target operation", True, ref.success)
    check("no closure", False, get("miss").grip)
    check(
        "drop after grasp retains G",
        True,
        get("drop").grip and get("drop").violation and not get("drop").success,
    )
    falling = steps("drop")
    check(
        "free tool falls after opening",
        True,
        max(s["tool"][2] for s in falling) - falling[-1]["tool"][2] > 0.03
        and not falling[-1]["held"],
    )
    check(
        "partial withdrawal",
        True,
        get("partial").grip
        and not get("partial").goal
        and 0 > max(s["clearance"] for s in steps("partial")) > -0.04,
    )
    check(
        "tube release after clearance",
        True,
        meta["spill"]["clear_step"] is not None
        and any(s["lost"] for s in steps("spill"))
        and not get("spill").success,
    )
    spill = steps("spill")
    check(
        "tube physically descends after release",
        True,
        max(s["tube"][2] for s in spill) - spill[-1]["tube"][2] > 0.03
        and spill[-1]["tool_target"] == 0,
    )
    check(
        "tool hit occupied neighbor",
        True,
        any(map(collision, hits)) and not get("neighbor").success,
    )
    key = tuple(meta["neighbor"]["key"])
    one = evaluate([key], {key: get("neighbor")})[0]
    check("multiple events one H", True, len(hits) > 1 and one["collision_trials"] == 1)
    check(
        "whole tube clears opening",
        True,
        any(
            s["clearance"] >= 0.002
            for s in map(
                json.loads,
                (pilot / "trajectories/T03-out-fork-both-01.jsonl")
                .read_text()
                .splitlines(),
            )
        ),
    )
    check("timeout", "timeout", get("timeout").status)
    check(
        "sensor missing rejected",
        True,
        meta["sensor"].get("status") == "unscorable"
        and meta["sensor"]["collision"] is None
        and tuple(meta["sensor"]["key"]) not in cases,
    )
    tools = {k[1] for k in outcomes}
    keys = {(k[2], k[3]) for k in outcomes}
    joint = {
        key for key in keys if all(outcomes["T03-out", t, *key].success for t in tools)
    }
    for report in reports:
        check("common " + report["tool"], len(joint), report["common_n"])
        if report["held"]:
            check(
                "factorization " + report["tool"],
                True,
                math.isclose(
                    report["SR_pct"] / 100,
                    report["GSR_pct"] / 100 * report["CSR_pct"] / 100,
                ),
            )
    return checks


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("pilot", type=Path)
    parser.add_argument("validation", type=Path)
    args = parser.parse_args()
    checks = inspect(args.pilot, args.validation)
    print(json.dumps(checks, indent=2))
    if not all(row["pass"] for row in checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
