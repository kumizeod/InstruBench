"""Score a complete, balanced plan of paired trials, one task direction at a time."""
import csv
import json
from collections import Counter
from dataclasses import asdict, dataclass, fields
from math import isfinite
from statistics import median

KEY = ("task", "tool", "condition", "case_id")


@dataclass(frozen=True)
class Outcome:
    grip: bool
    goal: bool
    collision: bool
    violation: bool
    status: str
    time_s: float
    path_m: float

    def __post_init__(self):
        if any(type(v) is not bool for v in (self.grip, self.goal, self.collision, self.violation)):
            raise ValueError("expected binary flags")
        if self.status not in ("ok", "timeout", "abort", "crash"):
            raise ValueError("unknown status")
        if self.goal and not self.grip:
            raise ValueError("goal requires confirmed initial grip")
        if not (isfinite(self.time_s) and self.time_s > 0 and isfinite(self.path_m) and self.path_m >= 0):
            raise ValueError("invalid duration or path")

    @property
    def success(self):
        return self.grip and self.goal and not (self.collision or self.violation) and self.status == "ok"

    def row(self, key):
        return dict(zip(KEY, key, strict=True), **{
            k: int(v) if isinstance(v, bool) else v for k, v in asdict(self).items()
        })


LOG = KEY + tuple(f.name for f in fields(Outcome))


def read(path, *, plan=False):
    result = {}
    with open(path, encoding="utf-8-sig", newline="") as handle:
        rows = csv.DictReader(handle, strict=True)
        if tuple(rows.fieldnames or ()) != (KEY if plan else LOG):
            raise ValueError(f"{path}: wrong header, expected {KEY if plan else LOG}")
        for row in rows:
            try:
                if None in row or not all(v and v.strip() for v in row.values()):
                    raise ValueError("missing or extra fields")
                key = tuple(row[k].strip() for k in KEY)
                if key in result:
                    raise ValueError(f"duplicate {key}")
                if plan:
                    result[key] = None
                    continue
                flags = [row[k] for k in LOG[4:8]]
                if not set(flags) <= {"0", "1"}:
                    raise ValueError("flags must be 0 or 1")
                result[key] = Outcome(*(v == "1" for v in flags), row["status"],
                                      float(row["time_s"]), float(row["path_m"]))
            except ValueError as error:
                raise ValueError(f"{path} line {rows.line_num}: {error}") from error
    if not result:
        raise ValueError(f"{path}: empty input")
    return result


def save(path, header, rows):
    with open(path, "x", encoding="utf-8", newline="") as handle:
        out = csv.DictWriter(handle, fieldnames=header)
        out.writeheader()
        out.writerows(rows)


def evaluate(plan, data):
    if not plan or set(plan) != set(data):
        raise ValueError(f"plan/log mismatch or empty plan: missing {len(set(plan)-set(data))}, "
                         f"extra {len(set(data)-set(plan))}")
    reports = []
    for task in sorted({k[0] for k in plan}):
        tools = sorted({m for q, m, _, _ in plan if q == task})
        cases = sorted({(c, s) for q, _, c, s in plan if q == task})
        counts = Counter(c for c, _ in cases)
        if len(set(counts.values())) != 1:
            raise ValueError(f"{task}: unequal condition sizes")
        if any((task, m, c, s) not in plan for m in tools for c, s in cases):
            raise ValueError(f"{task}: unpaired tools")
        common = [(c, s) for c, s in cases if all(data[task, m, c, s].success for m in tools)]
        for tool in tools:
            rows = {(c, s): data[task, tool, c, s] for c, s in cases}
            n = len(rows)
            held = sum(r.grip for r in rows.values())
            hits = sum(r.collision for r in rows.values())
            wins = Counter(c for (c, _), r in rows.items() if r.success)
            success = sum(wins.values())
            rates = {c: 100 * wins[c] / counts[c] for c in counts}
            worst = min(rates.values()) if len(counts) > 1 else None
            reports.append(dict(
                task=task, tool=tool, GSR_pct=100 * held / n,
                CSR_pct=100 * success / held if held else None,
                SR_pct=100 * success / n, Worst_SR_pct=worst,
                Time_s=median(rows[k].time_s for k in common) if common else None,
                Path_m=median(rows[k].path_m for k in common) if common else None,
                CR_pct=100 * hits / n, N=n, held=held, success=success,
                collision_trials=hits, common_n=len(common),
                worst_conditions=";".join(c for c in counts if rates[c] == worst),
                condition_sr_pct=json.dumps(rates, ensure_ascii=False),
                condition_counts=json.dumps({c: [wins[c], counts[c]] for c in counts}, ensure_ascii=False),
                status_counts=json.dumps(dict(sorted(Counter(r.status for r in rows.values()).items()))),
            ))
    return reports
