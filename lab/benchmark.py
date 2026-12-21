import sys, json, argparse, importlib.util
from pathlib import Path
from tasks import TASKS, expert, negative
from report import summarize

p = argparse.ArgumentParser(description="InstruBench v0.1 • Isaac Sim 5.1")
p.add_argument("--task", nargs="+", choices=list(TASKS), default=list(TASKS))
p.add_argument("--seeds", nargs="+", type=int, default=[0])
p.add_argument(
    "--policy",
    default="expert",
    help="expert, negative, check or a Python file defining act(obs)",
)
p.add_argument("--out", type=Path, default=Path("results"))
p.add_argument("--gui", action="store_true")
p.add_argument("--list", action="store_true")
args = p.parse_args()
if len(set(args.seeds)) != len(args.seeds) or len(set(args.task)) != len(args.task):
    p.error("Tasks and seeds must be unique within one run")
if args.policy not in ("expert", "negative", "check"):
    filename = Path(args.policy)
    if filename.suffix != ".py" or not filename.is_file():
        p.error("Expected a policy .py file")
    args.policy = str(filename.resolve())
args.out = args.out.resolve()
if args.list:
    for k, (_, desc, n) in TASKS.items():
        print(k, desc, n / 20, "s")
    sys.exit()
sys.argv = sys.argv[:1]
from isaacsim import SimulationApp

app = SimulationApp(dict(headless=not args.gui, multi_gpu=False, width=960, height=720))
try:
    from environment import Env

    env = Env(app, args.gui)
    args.out.mkdir(parents=True, exist_ok=True)
    results = []
    (args.out / "run.json").write_text(
        json.dumps(
            dict(
                benchmark="InstruBench",
                version="0.1",
                task_ids=args.task,
                seeds=args.seeds,
                policy=Path(args.policy).name,
                control_hz=20,
                gui=args.gui,
            ),
            indent=2,
        )
    )
    for name in ["expert", "negative"] if args.policy == "check" else [args.policy]:
        for seed in args.seeds:
            for t in args.task:
                print("BEGIN", name, t, seed, flush=True)
                if name in ["expert", "negative"]:
                    policy = expert if name == "expert" else negative
                else:
                    spec = importlib.util.spec_from_file_location("policy", name)
                    mod = importlib.util.module_from_spec(spec)
                    spec.loader.exec_module(mod)
                    policy = mod.act
                obs = env.reset(t, seed)
                done = False
                trace = [dict(observation=obs)]
                while not done:
                    act = policy(json.loads(json.dumps(obs)))
                    obs, reward, done, info = env.step(act)
                    trace.append(
                        dict(action=act, observation=obs, reward=reward, **info)
                    )
                row = dict(
                    task=t,
                    seed=seed,
                    policy=Path(name).stem,
                    success=bool(reward),
                    steps=obs["step"],
                    **info,
                )
                print("RESULT", row, obs, flush=True)
                results.append(row)
                (args.out / f"{Path(name).stem}-{t}-{seed}.json").write_text(
                    json.dumps(trace, indent=2, allow_nan=False)
                )
                (args.out / "results.json").write_text(json.dumps(results, indent=2))
    env.close()

    summarize(args.out, results)
    if args.policy == "check" and not all(
        r["success"] == (r["policy"] == "expert") for r in results
    ):
        raise RuntimeError("reference check failed")
except Exception:
    import traceback

    traceback.print_exc()
    raise
finally:
    app.close()
