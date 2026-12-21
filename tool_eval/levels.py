"""One level per campaign. Task adapters own scene, policy and observations."""

import argparse, importlib, json, random, re
from copy import deepcopy
from pathlib import Path
from datetime import datetime, timezone
from typing import Protocol
from .perturb import sample, KINDS


class Task(Protocol):
    task: str
    config: Path
    assets: tuple

    def run(self, app, c, key, folder, mode, gui, noise): ...


def load(name):
    module, member = name.split(":")
    return getattr(importlib.import_module(module), member)()


def schedule(task, tools, level, cases, c):
    if (
        level not in (1, 2, 3)
        or not tools
        or len(set(tools)) != len(tools)
        or not cases
    ):
        raise ValueError("invalid campaign")
    if any(not re.fullmatch(r"[A-Za-z0-9_.-]+", k) for k in [task, *tools]):
        raise ValueError("invalid identifier")
    plan = {}
    for i in cases:
        if i < 1:
            raise ValueError("case numbers start at 1")
        case = f"{i:02}"
        for condition in KINDS if level == 2 else ["standard"]:
            noise = sample(c, condition, case)
            for t in tools:
                key = (task, t, condition, case)
                if key in plan:
                    raise ValueError("duplicate trial")
                plan[key] = deepcopy(noise)
    keys = list(plan)
    random.Random(c["seed"]).shuffle(keys)
    return {k: plan[k] for k in keys}


def main(argv):
    from .run import freeze, execute

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--adapter")
    p.add_argument("--task")
    p.add_argument("--level", type=int, choices=[1, 2, 3], required=True)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--tool")
    g.add_argument("--tools", nargs="+")
    g = p.add_mutually_exclusive_group()
    g.add_argument("--num-trials", type=int)
    g.add_argument("--case-id", type=int, default=1)
    p.add_argument("--config", type=Path)
    p.add_argument("--agent")
    p.add_argument("--out", type=Path)
    g = p.add_mutually_exclusive_group()
    g.add_argument("--gui", action="store_true")
    g.add_argument("--headless", action="store_true")
    a = p.parse_args(argv)
    from .domains import SPECS, Bench

    if a.task in SPECS and not a.adapter:
        adapter = Bench(a.task)
        a.adapter = "tool_eval.domains:Bench"
    elif a.adapter:
        adapter = load(a.adapter)
    else:
        p.error("select --task from " + ", ".join(SPECS) + " or provide --adapter")
    if a.task and a.task != adapter.task:
        p.error("select matching --adapter")
    if a.level == 3 and not a.agent:
        p.error("Level 3 requires --agent module:factory")
    if a.level != 3 and a.agent:
        p.error("agent only available for Level 3")
    c = json.loads(adapter.config.read_text())
    if hasattr(adapter, "setup"):
        adapter.setup(c)
    if a.config:
        c.update(json.loads(a.config.read_text()))
    tools = a.tools or [a.tool]
    if not set(tools) <= c["tools"].keys():
        p.error("unknown tool")
    c.update(level=a.level, adapter=a.adapter, agent=a.agent, jitter_m=0.0)
    cases = range(1, a.num_trials + 1) if a.num_trials is not None else [a.case_id]
    samples = schedule(adapter.task, tools, a.level, cases, c)
    if (
        a.level == 3
        and not isinstance(adapter, Bench)
        and not hasattr(adapter, "environment")
    ):
        p.error(
            "Level 3 needs an adapter with environment() providing public sensors; scripted fallback disabled"
        )
    folder = (
        a.out
        or Path("records")
        / datetime.now(timezone.utc).strftime("L" + str(a.level) + "-%Y%m%dT%H%M%S%fZ")
    ).resolve()
    a.validation = False
    plan = list(samples)
    freeze(folder, c, plan, a, adapter.assets)
    (folder / "samples.json").write_text(
        json.dumps([dict(key=k, planned=v) for k, v in samples.items()], indent=2)
    )

    def run_one(app, c, key, folder, mode, gui):
        c = deepcopy(c)
        if a.level == 3 and not isinstance(adapter, Bench):
            from .agent import rollout

            with adapter.environment(app, c, key, folder, gui) as env:
                return rollout(load(a.agent), env)
        return adapter.run(app, c, key, folder, mode, gui, samples[key])

    execute(folder, c, plan, ["normal"] * len(plan), a, run_one)
