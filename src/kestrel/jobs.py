"""The three things you can do with a scenario, shared by the command line and the studio.

    run_job         fly once: metric report, plots, flight log, 3D viewer
    compare_job     fly with the defaults and with your changes, side by side
    estimators_job  fly once per estimator and compare the estimates with the truth
"""

import json
from dataclasses import dataclass, field, replace
from pathlib import Path

from kestrel import simulate
from kestrel.fc.estimator import ESTIMATORS
from kestrel.scenarios.scenario import Scenario
from kestrel.tools import export_viewer, metrics, plots
from kestrel.tools.overrides import ParamChange, RunConfig


@dataclass
class JobResult:
    report: str                                 # markdown tables
    files: dict[str, Path] = field(default_factory=dict)   # title -> file


def run_job(scenario: Scenario, cfg: RunConfig, changes: tuple[ParamChange, ...],
            out: Path, json_report: dict | None = None) -> JobResult:
    out.mkdir(parents=True, exist_ok=True)
    log = simulate.run(scenario, cfg, changes)
    results = metrics.evaluate(scenario, log)
    res = JobResult(metrics.format_report(results))

    change_marks = [(c.t, c.label) for c in changes]
    stem = out / scenario.name
    res.files["Overview"] = Path(plots.plot_overview(
        log, f"{stem}.png", title=f"Kestrel: {scenario.name}",
        markers=scenario.disturbance_times(), changes=change_marks))
    if scenario.mission:
        res.files["Route (top view)"] = Path(plots.plot_route(
            log, f"{stem}_xy.png", title=f"Kestrel: {scenario.name}"))
    if cfg.sensors.model != "ideal":
        res.files["Sensors vs truth"] = Path(plots.plot_sensors(
            log, f"{stem}_sensors.png",
            title=f"Kestrel: {scenario.name}, {cfg.sensors.model} sensors"))
    if cfg.fc_estimator != "ideal" or cfg.sensors.model != "ideal":
        res.files["Estimate minus truth"] = Path(plots.plot_estimators(
            {cfg.fc_estimator: log}, f"{stem}_estimation.png",
            title=f"Kestrel: {scenario.name}, estimate minus truth"))
    data = export_viewer.log_to_viewer_data(log)
    res.files["Flight log"] = Path(export_viewer.write_json(data, f"{stem}_log.json"))
    events = sorted(scenario.events() + [(t, f"Set {lbl}") for t, lbl in change_marks])
    res.files["3D viewer"] = Path(export_viewer.write_viewer(data, out / "viewer.html",
                                                             events=events))
    if json_report is not None:
        report = {**json_report, "checks": metrics.to_dict(results)}
        rep = Path(f"{stem}_report.json")
        rep.write_text(json.dumps(report, indent=2, ensure_ascii=False))
        res.files["Report"] = rep
    return res


def compare_job(scenario: Scenario, cfg: RunConfig,
                changes: tuple[ParamChange, ...]) -> JobResult:
    base = metrics.evaluate(scenario, simulate.run(scenario))
    variant = metrics.evaluate(scenario, simulate.run(scenario, cfg, changes))
    return JobResult(metrics.format_comparison(base, variant, labels=("default", "yours")))


def estimators_job(scenario: Scenario, cfg: RunConfig, changes: tuple[ParamChange, ...],
                   out: Path) -> JobResult:
    """Every estimator on the same flight. Sensors default to realistic here."""
    out.mkdir(parents=True, exist_ok=True)
    logs, results = {}, {}
    for name in ESTIMATORS:
        logs[name] = simulate.run(scenario, replace(cfg, fc_estimator=name), changes)
        results[name] = metrics.evaluate(scenario, logs[name])
    head = (f"{cfg.sensors.model} sensors, seed {cfg.sensors.seed}. "
            "'ideal' reads the true attitude and the raw position sensors: a reference.")
    report = "\n\n".join([
        head,
        metrics._estimation_table({n: r["Estimation"] for n, r in results.items()
                                   if "Estimation" in r}),
        metrics.format_flight_table(results)])
    png = plots.plot_estimators({n: lg for n, lg in logs.items() if n != "ideal"},
                                out / f"{scenario.name}_estimators.png",
                                title=f"Kestrel: {scenario.name}, estimate minus truth "
                                      f"({cfg.sensors.model} sensors)")
    return JobResult(report, {"Estimate minus truth, all estimators": Path(png)})


def command_line(kind: str, scenario: str, set_items: list[str], at_items: list[str]) -> str:
    """The `uv run kestrel ...` command that does the same as a studio button."""
    parts = ["uv run kestrel", kind, "--scenario", scenario]
    parts += [f"--set {s}" for s in set_items] + [f"--at {a}" for a in at_items]
    return " ".join(parts)
