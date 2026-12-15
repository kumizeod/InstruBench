"""Independent review of geometry evidence. No credentials, photos or CAD in reports."""

import json, math, os, argparse
from pathlib import Path
import models


def load(p):
    return json.loads(p.read_text(encoding="utf-8-sig"))


def write(p, x):
    p.write_text(
        json.dumps(x, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8"
    )


def num(x):
    return type(x) in (float, int) and math.isfinite(x)


def collect(scene, config, benchmark=None):
    report = load(scene / "report.json")
    limit = config.get("tolerance_mm", 1)
    if not num(limit) or limit <= 0:
        raise ValueError("Invalid tolerance")
    issues = []
    metrics = []
    if not report.get("assets_resolved") or not (scene / "lab.usda").is_file():
        issues.append("unresolved_assets")
    if not report.get("instruments"):
        issues.append("no_instruments")
    for i, part in enumerate(report["instruments"].values()):
        views = part.get("depth_holdout", {})
        if not views:
            issues.append(f"part{i}:no_holdout")
        for j, (name, v) in enumerate(views.items()):
            p = v.get("p95_abs_mm")
            cov = v.get("paired_coverage")
            metrics.append(
                dict(
                    part=i,
                    view=j,
                    p95_mm=p,
                    coverage=cov,
                    iou=part.get("views", {}).get(name, {}).get("iou"),
                )
            )
            if not num(p) or not 0 <= p <= limit:
                issues.append(f"part{i}:view{j}:depth")
            if not num(cov) or not 0.85 <= cov <= 1:
                issues.append(f"part{i}:view{j}:coverage")
        if "size_error_mm" in part and any(
            abs(t) > limit for t in part["size_error_mm"]
        ):
            issues.append(f"part{i}:extent")
    issues.extend(report.get("mixed_issues", []))
    checks = config.get("dimension_errors_mm", [])
    if any(not num(v) or abs(v) > limit for v in checks):
        issues.append("external_dimensions")
    score = None
    if benchmark is not None:
        if not all(
            num(benchmark.get(k)) for k in ("score", "pass_at")
        ) or benchmark.get("direction") not in ("higher", "lower"):
            raise ValueError("Expected score, pass_at, direction=higher|lower")
        score = {k: benchmark[k] for k in ("score", "pass_at", "direction")}
        if (score["score"] - score["pass_at"]) * (
            1 if score["direction"] == "higher" else -1
        ) < 0:
            issues.append("benchmark_failed")
    display_report = scene / "display" / "report.json"
    appearance = None
    if display_report.is_file():
        display = load(display_report)
        if display.get("visual_only"):
            parts = display["parts"]
            appearance = dict(
                parametric=True,
                closed_groups=sum(bool(v["closed"]) for v in parts.values()),
                groups=len(parts),
                rotor_positions=display["rotor_positions"],
                bottom_present="BottomPlate" in parts,
                inferred=display["inferred"],
            )
        else:
            appearance = (
                display.get("instruments", {}).get("Instrument", {}).get("appearance")
            )
    return dict(
        stage="real2sim",
        display_appearance=appearance,
        source=config["source"],
        tolerance_mm=limit,
        metrics=metrics,
        issues=issues,
        benchmark=score,
        dimension_errors_mm=checks,
    )


schema = dict(
    type="object",
    additionalProperties=False,
    required=["verdict", "reason", "next_check"],
    properties=dict(
        verdict=dict(type="string", enum=["proceed", "revise", "uncertain"]),
        reason=dict(type="string"),
        next_check=dict(type="string"),
    ),
)


def ask(which, e):
    prompt = (
        "展示版应尽量贴近实物，外壳平整连贯、边缘干净，避免破洞、悬浮碎片、毛刺和贴图接缝。"
        "优先复核前面板与侧板接缝、底边和上盖。保留真实通风槽、接口、孔位和机械间隙。"
        "开放边数量不等于缺陷数量。未提供图像时不可声称已目视检查，展示补面不能作为精度证据。"
        "独立审查 Real2Sim 几何模型是否适合交给设计工具。只按所给数字判断。缺失 benchmark 表示尚未评分。不得宣称通过物理验证、实机精度或最终验收。缺证据时说明不足。仅返回 JSON，正文用中文。格式 "
        + json.dumps(schema)
        + " 数据 "
        + json.dumps(e)
    )
    try:
        a = models.gpt(prompt, [], schema) if which == "gpt" else models.claude(prompt)
        if a["verdict"] not in ("proceed", "revise", "uncertain") or not all(
            isinstance(a[k], str) for k in schema["required"]
        ):
            raise ValueError()
        return {k: a[k] for k in schema["required"]}
    except Exception as exc:
        return dict(
            verdict="unavailable",
            reason=str(exc) if type(exc) == RuntimeError else "Invalid API response",
            next_check="检查模型权限和配置，再单独重试审查",
        )


def review(scene, config, benchmark=None, offline=False):
    e = collect(scene, config, benchmark)
    mode = config.get("claude", "off")
    if mode not in ("off", "auto", "manual"):
        raise ValueError("Invalid review mode")
    before = not offline and (
        mode == "manual" or (mode == "auto" and bool(e["issues"]))
    )
    second = ask("claude", e) if before else None
    prompt_data = e
    if second and second["verdict"] != "unavailable":
        prompt_data = {**e, "independent_review": second}
    main = (
        ask("gpt", prompt_data)
        if not offline and (not config.get("local_rgbd") or os.getenv("OPENAI_API_KEY"))
        else dict(verdict="skipped")
    )
    trigger = (
        mode == "manual"
        or mode == "auto"
        and (
            bool(e["issues"])
            or main["verdict"] != "proceed"
            or any(
                num(x["p95_mm"]) and x["p95_mm"] >= 0.9 * e["tolerance_mm"]
                for x in e["metrics"]
            )
        )
    )
    if trigger and not offline and not before:
        second = ask("claude", e)
    ready = (
        not e["issues"]
        and main["verdict"] == "proceed"
        and (not trigger or second and second["verdict"] == "proceed")
    )
    decision = "candidate" if ready else "needs_review"
    result = dict(
        evidence=e,
        gpt=main,
        claude=second,
        claude_requested=bool(trigger),
        feedback_passed_to_gpt="independent_review" in prompt_data
        and main["verdict"] not in ("skipped", "unavailable"),
        decision=decision,
    )
    write(scene / "review.json", result)
    write(
        scene / "handoff.json",
        dict(
            version=1,
            stage="real2sim",
            geometry=decision,
            scene="lab.usda",
            parts="parts.json",
            units="m",
            up="Z",
            review="review.json",
            design_tool="pending",
            benchmark="provided" if benchmark else "pending",
        ),
    )
    print(decision, e["issues"])
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("scene", type=Path)
    p.add_argument("--claude", choices=["off", "auto", "manual"])
    p.add_argument("--benchmark", type=Path)
    p.add_argument("--offline", action="store_true")
    a = p.parse_args()
    cfg = load(a.scene / "pipeline.json")
    if a.claude:
        cfg["claude"] = a.claude
    review(a.scene, cfg, load(a.benchmark) if a.benchmark else None, a.offline)
