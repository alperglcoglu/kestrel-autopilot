"""Step-response metrics."""

import numpy as np


def step_metrics(t, y, y_sp, t0, t1):
    """Rise time to 90 % of the target (s, from t0) and overshoot (%) within [t0, t1).

    The target is the setpoint value at t0. Assumes a positive step from ~0.
    """
    m = (t >= t0) & (t < t1)
    tt, yy, target = t[m] - t0, y[m], float(y_sp[m][0])
    reached = yy >= 0.9 * target
    rise = tt[np.argmax(reached)] if np.any(reached) else np.nan
    overshoot = (yy.max() - target) / target * 100
    return float(rise), float(overshoot)


def format_table(results: dict, reference: dict | None = None) -> str:
    """Markdown table of {name: (rise_s, overshoot_pct)}, optionally next to a reference."""
    if reference is None:
        lines = ["| Test | Rise (90 %) | Overshoot |", "|---|---|---|"]
        for name, (rise, os_) in results.items():
            lines.append(f"| {name} | {rise * 1000:.0f} ms | {os_:.1f} % |")
    else:
        lines = ["| Test | Rise (90 %) | Reference | Overshoot | Reference |",
                 "|---|---|---|---|---|"]
        for name, (rise, os_) in results.items():
            r_rise, r_os = reference.get(name, (np.nan, np.nan))
            lines.append(f"| {name} | {rise * 1000:.0f} ms | {r_rise * 1000:.0f} ms "
                         f"| {os_:.1f} % | {r_os:.1f} % |")
    return "\n".join(lines)
