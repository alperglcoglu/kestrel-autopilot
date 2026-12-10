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
    "x": ("pos", 0, "pos_sp", "m", 1.0),
    "y": ("pos", 1, "pos_sp", "m", 1.0),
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


@dataclass
class HoldResult:
    max_error: float        # largest |position - setpoint| in the window (m)
    rms_error: float        # m
    final_error: float      # at the end of the window (m)
    window: float           # s


@dataclass
class MissionResult:
    completed: bool
    lap_time: float             # s from mission start to the last waypoint (nan if not done)
    arrivals: list              # s from mission start, one per reached waypoint
    max_cross_track: float      # m, largest distance from the straight-line route
    rms_cross_track: float      # m


@dataclass
class EstimationResult:
    """How far the FC's estimate was from the truth over the whole run."""

    att_rms: tuple              # deg, roll / pitch / yaw
    att_max: tuple              # deg
    pos_rms: float              # m, norm of the 3D error
    vel_rms: float              # m/s
    gyro_bias_err: float        # deg/s, norm of the error at the end (nan if unknown)


def estimation_metrics(log) -> EstimationResult:
    from kestrel.rotations import q_to_euler
    est = np.array([q_to_euler(q) for q in log["est_q"]])
    true = np.array([q_to_euler(q) for q in log["true_q"]])
    err = np.degrees(est - true)
    err[:, 2] = (err[:, 2] + 180) % 360 - 180
    pos = np.linalg.norm(log["est_pos"] - log["true_pos"], axis=1)
    vel = np.linalg.norm(log["est_vel"] - log["true_vel"], axis=1)
    bias = np.nan
    if "true_gyro_bias" in log:
        bias = float(np.degrees(np.linalg.norm(log["est_gyro_bias"][-1]
                                               - log["true_gyro_bias"][-1])))
    return EstimationResult(tuple(np.sqrt((err ** 2).mean(axis=0)).round(4).tolist()),
                            tuple(np.abs(err).max(axis=0).round(4).tolist()),
                            float(np.sqrt((pos ** 2).mean())), float(np.sqrt((vel ** 2).mean())),
                            bias)


def _distance_to_polyline(p, pts):
    """Distance from each row of p to the polyline through pts."""
    best = np.full(len(p), np.inf)
    for a, b in zip(pts[:-1], pts[1:], strict=True):
        ab = b - a
        L2 = ab @ ab
        u = np.clip(((p - a) @ ab) / L2, 0, 1) if L2 > 0 else np.zeros(len(p))
        best = np.minimum(best, np.linalg.norm(p - (a + u[:, None] * ab), axis=1))
    return best


def mission_metrics(log) -> MissionResult:
    t, idx, pos, wps = log["t"], log["wp_idx"], log["pos"], log["waypoints"]
    active = np.flatnonzero(idx >= 0)
    if len(active) == 0 or len(wps) == 0:
        return MissionResult(False, np.nan, [], np.nan, np.nan)
    i0 = active[0]
    t0 = t[i0]
    arrivals = []
    for k in range(len(wps)):
        hit = np.flatnonzero(idx[i0:] > k)
        if len(hit) == 0:
            break
        arrivals.append(float(t[i0 + hit[0]] - t0))
    completed = len(arrivals) == len(wps)
    i_end = i0 + (np.flatnonzero(idx[i0:] >= len(wps))[0] if completed else len(idx[i0:]) - 1)
    route = np.vstack([pos[i0], wps])                # the vehicle starts the route from here
    xt = _distance_to_polyline(pos[i0:i_end + 1], route)
    return MissionResult(completed, arrivals[-1] if completed else np.nan, arrivals,
                         float(xt.max()), float(np.sqrt(np.mean(xt**2))))


def position_hold(t, pos, pos_sp, t0, t1) -> HoldResult:
    m = (t >= t0) & (t < t1)
    err = np.linalg.norm(pos[m] - pos_sp[m], axis=1)
    return HoldResult(float(err.max()), float(np.sqrt(np.mean(err**2))), float(err[-1]),
                      t1 - t0)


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


def evaluate(scenario, log) -> dict:
    """Run every check of the scenario on a log -> {name: StepResult | HoldResult}."""
    t = log["t"]
    results = {}
    for c in scenario.checks:
        if not hasattr(c, "t0"):                     # MissionCheck
            results[c.name] = mission_metrics(log)
            continue
        if not hasattr(c, "signal"):                 # HoldCheck
            results[c.name] = position_hold(t, log["pos"], log["pos_sp"], c.t0, c.t1)
            continue
        key, col, sp_key, unit, scale = SIGNALS[c.signal]
        y = (log[key][:, col] if log[key].ndim == 2 else log[key]) * scale
        sp = (log[sp_key][:, col] if log[sp_key].ndim == 2 else log[sp_key]) * scale
        i0 = int(np.searchsorted(t, c.t0))
        s0, s1 = float(sp[max(i0 - 1, 0)]), float(sp[i0])
        rise, os_, settle, rms = step_response(t, y, s0, s1, c.t0, c.t1)
        results[c.name] = StepResult(s0, s1, unit, rise, os_, settle, rms, c.t1 - c.t0)
    # with ideal sensors and the ideal estimator the estimate is the truth: nothing to show
    if "est_q" in log and (log.get("estimator", "ideal"), log.get("sensor_model", "ideal")) \
            != ("ideal", "ideal"):
        results["Estimation"] = estimation_metrics(log)
    return results


def _ms(x, window=None):
    if np.isnan(x):
        return f"> {window * 1000:.0f} ms" if window else "—"
    return f"{x * 1000:.0f} ms"


def _pct(x):
    return "—" if np.isnan(x) else f"{x:.1f} %"


def format_report(results: dict) -> str:
    steps = {n: r for n, r in results.items() if isinstance(r, StepResult)}
    holds = {n: r for n, r in results.items() if isinstance(r, HoldResult)}
    missions = {n: r for n, r in results.items() if isinstance(r, MissionResult)}
    estim = {n: r for n, r in results.items() if isinstance(r, EstimationResult)}
    out = []
    if missions:
        lines = ["| Mission | Completed | Lap time | Arrivals (s) | Max cross-track "
                 "| RMS cross-track |", "|---|---|---|---|---|---|"]
        for name, r in missions.items():
            arr = ", ".join(f"{a:.1f}" for a in r.arrivals) or "—"
            lap = "—" if np.isnan(r.lap_time) else f"{r.lap_time:.2f} s"
            lines.append(f"| {name} | {'yes' if r.completed else 'no'} | {lap} | {arr} "
                         f"| {r.max_cross_track * 100:.1f} cm | {r.rms_cross_track * 100:.1f} cm |")
        out.append("\n".join(lines))
    if steps:
        out.append(_step_table(steps))
    if holds:
        lines = ["| Position hold | Max error | RMS error | Final error |", "|---|---|---|---|"]
        for name, r in holds.items():
            lines.append(f"| {name} | {r.max_error * 100:.1f} cm | {r.rms_error * 100:.1f} cm "
                         f"| {r.final_error * 100:.2f} cm |")
        out.append("\n".join(lines))
    for r in estim.values():
        out.append(_estimation_table({"estimate": r}))
    return "\n\n".join(out)


def _estimation_table(results: dict) -> str:
    """One row per estimator (or run): estimate minus truth."""
    lines = ["| Estimate error | Attitude RMS r / p / y | Attitude max r / p / y | Position RMS "
             "| Velocity RMS | Gyro bias at end |", "|---|---|---|---|---|---|"]
    for name, r in results.items():
        bias = "—" if np.isnan(r.gyro_bias_err) else f"{r.gyro_bias_err:.3f} °/s"
        lines.append(f"| {name} | {' / '.join(f'{v:.2f}' for v in r.att_rms)} ° "
                     f"| {' / '.join(f'{v:.1f}' for v in r.att_max)} ° | {r.pos_rms * 100:.1f} cm "
                     f"| {r.vel_rms * 100:.1f} cm/s | {bias} |")
    return "\n".join(lines)


def _step_table(results: dict[str, StepResult]) -> str:
    lines = ["| Check | Rise (90 %) | Overshoot | Settling (2 %) | RMS error |",
             "|---|---|---|---|---|"]
    for name, r in results.items():
        settling = _ms(r.settling, r.window)
        lines.append(f"| {name} | {_ms(r.rise)} | {_pct(r.overshoot)} | {settling} "
                     f"| {r.rms_error:.3f} {r.unit} |")
    return "\n".join(lines)


def format_comparison(base: dict[str, StepResult], other: dict[str, StepResult],
                      labels=("baseline", "variant")) -> str:
    """Side-by-side table of two runs of the same scenario."""
    a, b = labels
    lines = [f"| Check | Metric | {a} | {b} | Δ |", "|---|---|---|---|---|"]
    for name in base:
        if isinstance(base[name], EstimationResult) or name not in other:
            continue
        r0, r1 = base[name], other[name]
        if isinstance(r0, MissionResult):
            rows = [("Lap time", r0.lap_time, r1.lap_time, "s", 2),
                    ("Max cross-track", r0.max_cross_track * 100, r1.max_cross_track * 100,
                     "cm", 1),
                    ("RMS cross-track", r0.rms_cross_track * 100, r1.rms_cross_track * 100,
                     "cm", 1)]
            for i, (metric, v0, v1, unit, nd) in enumerate(rows):
                def g(v, nd=nd, unit=unit):
                    return "—" if np.isnan(v) else f"{v:.{nd}f} {unit}"
                d = "—" if np.isnan(v1 - v0) else f"{v1 - v0:+.{nd}f}"
                lines.append(f"| {name if i == 0 else ''} | {metric} | {g(v0)} | {g(v1)} | {d} |")
            continue
        if isinstance(r0, HoldResult):
            rows = [("Max error", r0.max_error * 100, r1.max_error * 100, "cm", 1),
                    ("RMS error", r0.rms_error * 100, r1.rms_error * 100, "cm", 1),
                    ("Final error", r0.final_error * 100, r1.final_error * 100, "cm", 2)]
            for i, (metric, v0, v1, unit, nd) in enumerate(rows):
                lines.append(f"| {name if i == 0 else ''} | {metric} | {v0:.{nd}f} {unit} "
                             f"| {v1:.{nd}f} {unit} | {v1 - v0:+.{nd}f} |")
            continue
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
    est = {lbl: r["Estimation"] for lbl, r in zip(labels, (base, other), strict=True)
           if "Estimation" in r}
    if est:
        lines += ["", _estimation_table(est)]
    return "\n".join(lines)


def to_dict(results: dict) -> dict:
    """JSON-friendly form (NaN -> None)."""
    def clean(d):
        return {k: (None if isinstance(v, float) and np.isnan(v) else v) for k, v in d.items()}
    return {name: clean(asdict(r)) for name, r in results.items()}


def format_flight_table(results: dict[str, dict]) -> str:
    """The scenario checks side by side for several runs ({run name: evaluate() result})."""
    names = list(results)
    first = results[names[0]]

    def lap(r):
        return "not done" if np.isnan(r.lap_time) else f"{r.lap_time:.2f} s"

    rows = {
        StepResult: [("Overshoot", lambda r: _pct(r.overshoot)),
                     ("Settling", lambda r: _ms(r.settling, r.window))],
        HoldResult: [("Max error", lambda r: f"{r.max_error * 100:.1f} cm"),
                     ("Final error", lambda r: f"{r.final_error * 100:.1f} cm")],
        MissionResult: [("Lap time", lap),
                        ("Max cross-track", lambda r: f"{r.max_cross_track * 100:.1f} cm")],
    }
    lines = ["| Check | Metric | " + " | ".join(names) + " |",
             "|---|---|" + "---|" * len(names)]
    for check, r0 in first.items():
        for i, (metric, fmt) in enumerate(rows.get(type(r0), [])):
            cells = " | ".join(fmt(results[n][check]) for n in names)
            lines.append(f"| {check if i == 0 else ''} | {metric} | {cells} |")
    return "\n".join(lines)
