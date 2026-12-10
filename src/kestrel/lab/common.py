"""Pieces shared by the labs: pass/fail checks and a short description of a controller."""

from dataclasses import dataclass


@dataclass
class Check:
    name: str
    passed: bool
    value: str
    hint: str


def format_grade(checks: list[Check]) -> str:
    lines = []
    for c in checks:
        mark = "PASS" if c.passed else "FAIL"
        lines.append(f"  [{mark}] {c.name:<45} {c.value}")
        if not c.passed:
            lines.append(f"         hint: {c.hint}")
    n = sum(c.passed for c in checks)
    lines.append(f"\n  {n} / {len(checks)} checks passed")
    return "\n".join(lines)


def describe(controller, known=()) -> str:
    """The controller's own numeric settings, e.g. "kp=20, kd=5" (call before flying)."""
    items = [f"{k}={v:g}" for k, v in vars(controller).items()
             if k not in known and isinstance(v, (int, float)) and not isinstance(v, bool)]
    return ", ".join(items) or "no settings"
