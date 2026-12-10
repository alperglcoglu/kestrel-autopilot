"""Step-response metrics and reports.

For a step from s0 to s1 (amplitude A = s1 - s0) starting at t0, with response y:

  rise time     time from t0 until y first covers 90 % of the step
  overshoot     largest excursion past s1, in % of |A|
  settling time time from t0 after which |y - s1| stays within 2 % of |A|
  RMS error     sqrt(mean((y - s1)^2)) over the window (includes the transient)
"""

from dataclasses import asdict, dataclass

import numpy as np

SIGNALS = {
    # name: (log key, column, setpoint key, unit, scale to display unit)
    "altitude": ("pos", 2, "z_sp", "m", 1.0),
    "roll": ("eul", 0, "eul_sp", "°", 180 / np.pi),
    "pitch": ("eul", 1, "eul_sp", "°", 180 / np.pi),
    "yaw": ("eul", 2, "eul_sp", "°", 180 / np.pi),
}


@dataclass
class StepResult:
    start: float            # setpoint before the step (display unit)
    target: float           # setpoint after the step (display unit)
    unit: str
    rise: float             # s
    overshoot: float        # %
    settling: float         # s (nan if it never settles inside the window)
    rms_error: float        # display unit
    window: float           # length of the evaluation window (s)


def step_response(t, y, s0, s1, t0, t1, band=0.02):
    """Metrics of response y(t) to a setpoint step s0 -> s1 at t0, evaluated over [t0, t1)."""
    m = (t >= t0) & (t < t1)
    tt, yy = t[m] - t0, y[m]
    amp = s1 - s0
    rms = float(np.sqrt(np.mean((yy - s1) ** 2)))
    if amp == 0:                                     # no step in this window
        return np.nan, np.nan, np.nan, rms
    sgn = 1.0 if amp >= 0 else -1.0
    progress = (yy - s0) * sgn                       # how far along the step, same unit
    reached = progress >= 0.9 * abs(amp)
    rise = float(tt[np.argmax(reached)]) if np.any(reached) else np.nan
    overshoot = max(0.0, float(((yy - s1) * sgn).max()) / abs(amp) * 100)

    outside = np.abs(yy - s1) > band * abs(amp)
    if not outside.any():
        settling = 0.0
    elif outside[-1]:
        settling = np.nan
    else:
        settling = float(tt[np.flatnonzero(outside)[-1] + 1])
    return rise, overshoot, settling, rms


def evaluate(scenario, log) -> dict[str, StepResult]:
    """Run every StepCheck of the scenario on a log."""
    t = log["t"]
    results = {}
    for c in scenario.checks:
        key, col, sp_key, unit, scale = SIGNALS[c.signal]
        y = (log[key][:, col] if log[key].ndim == 2 else log[key]) * scale
        sp = (log[sp_key][:, col] if log[sp_key].ndim == 2 else log[sp_key]) * scale
        i0 = int(np.searchsorted(t, c.t0))
        s0, s1 = float(sp[max(i0 - 1, 0)]), float(sp[i0])
        rise, os_, settle, rms = step_response(t, y, s0, s1, c.t0, c.t1)
        results[c.name] = StepResult(s0, s1, unit, rise, os_, settle, rms, c.t1 - c.t0)
    return results


def _ms(x, window=None):
    if np.isnan(x):
        return f"> {window * 1000:.0f} ms" if window else "—"
    return f"{x * 1000:.0f} ms"


def format_report(results: dict[str, StepResult]) -> str:
    lines = ["| Check | Rise (90 %) | Overshoot | Settling (2 %) | RMS error |",
             "|---|---|---|---|---|"]
    for name, r in results.items():
        settling = _ms(r.settling, r.window)
        lines.append(f"| {name} | {_ms(r.rise)} | {r.overshoot:.1f} % | {settling} "
                     f"| {r.rms_error:.3f} {r.unit} |")
    return "\n".join(lines)


def format_comparison(base: dict[str, StepResult], other: dict[str, StepResult],
                      labels=("baseline", "variant")) -> str:
    """Side-by-side table of two runs of the same scenario."""
    a, b = labels
    lines = [f"| Check | Metric | {a} | {b} | Δ |", "|---|---|---|---|---|"]
    for name in base:
        r0, r1 = base[name], other[name]
        rows = [
            ("Rise", r0.rise * 1000, r1.rise * 1000, "ms", 0),
            ("Overshoot", r0.overshoot, r1.overshoot, "%", 1),
            ("Settling", r0.settling * 1000, r1.settling * 1000, "ms", 0),
            ("RMS error", r0.rms_error, r1.rms_error, r0.unit, 3),
        ]
        for i, (metric, v0, v1, unit, nd) in enumerate(rows):
            def f(v, nd=nd, unit=unit, win=r0.window * 1000):
                if np.isnan(v):
                    return f"> {win:.0f} ms" if unit == "ms" else "—"
                return f"{v:.{nd}f} {unit}"
            d = v1 - v0
            dtxt = "—" if np.isnan(d) else f"{d:+.{nd}f}"
            lines.append(f"| {name if i == 0 else ''} | {metric} | {f(v0)} | {f(v1)} | {dtxt} |")
    return "\n".join(lines)


def to_dict(results: dict[str, StepResult]) -> dict:
    """JSON-friendly form (NaN -> None)."""
    def clean(d):
        return {k: (None if isinstance(v, float) and np.isnan(v) else v) for k, v in d.items()}
    return {name: clean(asdict(r)) for name, r in results.items()}
