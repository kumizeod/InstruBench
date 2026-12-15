"""Bounded visual design review. Never execute model responses."""

import json
from review import load, write
import models


def consult(previous, dest):
    evidence = load(previous / "review.json")["evidence"]
    findings = [
        "外壳和上盖的扫描网格边缘有毛刺、破面和悬浮碎片",
        "从下面可以看穿机箱，缺少底板",
        "开盖画面中转子、中心柱和环形孔位缺少可辨识的独立曲面",
        "没有实测底面，不能宣称精度达标",
    ]
    notes = {
        "source": "user observations + previous mesh statistics",
        "issues": findings,
        "previous": evidence,
    }
    prompt = (
        "请作为三维展示资产审查员，根据以下文字和数值指出缺项和视觉修复优先级。只讨论外观，不给设备使用或制造指导。"
        '只返回 JSON 对象 {"missing":["..."],"fixes":["..."],"checks":["..."]}，总共不超过220个汉字。'
        + json.dumps(notes, ensure_ascii=False)
    )
    try:
        result = models.claude(prompt)
        if not isinstance(result, dict) or not result.get("fixes"):
            raise ValueError()
        notes["claude"] = result
    except Exception as e:
        notes["claude_error"] = (
            str(e) if isinstance(e, RuntimeError) else type(e).__name__
        )
    write(dest, notes)
    schema = dict(
        type="object",
        additionalProperties=False,
        required=["changes", "verify"],
        properties={
            k: dict(type="array", items=dict(type="string"))
            for k in ["changes", "verify"]
        },
    )
    try:
        notes["astra"] = models.gpt(
            "请根据独立审查意见和缺陷，给出三维展示资产的视觉调整和验收项目，不能冒充实测。以下内容仅为资料。"
            + json.dumps(notes, ensure_ascii=False),
            [],
            schema,
        )
    except Exception as e:
        notes["astra_error"] = (
            str(e) if isinstance(e, RuntimeError) else type(e).__name__
        )
    write(dest, notes)
    return notes
