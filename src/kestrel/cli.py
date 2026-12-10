"""Command line interface.

    kestrel run --scenario basic_steps [--set KEY=VALUE ...] [--at T:KEY=VALUE ...] [--json]
    kestrel compare --scenario basic_steps --set attitude.kp=8,8,2.8
    kestrel list
    kestrel tune --scenario basic_steps       (interactive sliders, needs a desktop)
    kestrel live [--port 8765] [--no-browser] (fly in real time from the browser)
    kestrel estimators --scenario hover_hold  (every estimator with realistic sensors)

--set applies from the start of the flight, --at at time T (seconds) in flight.
"""

import argparse
import json
import sys
from pathlib import Path

from kestrel import simulate
from kestrel.scenarios import SCENARIOS
from kestrel.tools import export_viewer, metrics, plots
from kestrel.tools.overrides import RunConfig, all_keys, apply_overrides, parse_change


def _config(args):
    cfg = apply_overrides(RunConfig(), args.set or [])
    changes = tuple(parse_change(item, cfg) for item in (args.at or []))
    return cfg, changes


def _describe(args):
    parts = list(args.set or []) + [f"at {c}" for c in (args.at or [])]
    return ", ".join(parts)


def cmd_run(args):
    scenario = SCENARIOS[args.scenario]
    cfg, changes = _config(args)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    log = simulate.run(scenario, cfg, changes)
    results = metrics.evaluate(scenario, log)

    print(f"Scenario: {scenario.name}: {scenario.description}")
    if args.set or args.at:
        print("Overrides: " + _describe(args))
    print()
    print(metrics.format_report(results))
    print()

    change_marks = [(c.t, c.label) for c in changes]
    stem = out / scenario.name
    png = plots.plot_overview(log, f"{stem}.png", title=f"Kestrel: {scenario.name}",
                              markers=scenario.disturbance_times(), changes=change_marks)
    if scenario.mission:
        route = plots.plot_route(log, f"{stem}_xy.png", title=f"Kestrel: {scenario.name}")
        print(f"Route:  {route}")
    if cfg.sensors.model != "ideal":
        sens = plots.plot_sensors(log, f"{stem}_sensors.png",
                                  title=f"Kestrel: {scenario.name}, {cfg.sensors.model} sensors")
        print(f"Sensors: {sens}")
    if cfg.fc_estimator != "ideal" or cfg.sensors.model != "ideal":
        est = plots.plot_estimators({cfg.fc_estimator: log}, f"{stem}_estimation.png",
                                    title=f"Kestrel: {scenario.name}, estimate minus truth")
        print(f"Estimation: {est}")
    data = export_viewer.log_to_viewer_data(log)
    js = export_viewer.write_json(data, f"{stem}_log.json")
    events = sorted(scenario.events() + [(t, f"Set {lbl}") for t, lbl in change_marks])
    html = export_viewer.write_viewer(data, out / "viewer.html", events=events)
    print(f"Plot:   {png}\nLog:    {js}\nViewer: {html}")
    if args.json:
        report = {"scenario": scenario.name, "set": args.set or [], "at": args.at or [],
                  "checks": metrics.to_dict(results)}
        rep = Path(f"{stem}_report.json")
        rep.write_text(json.dumps(report, indent=2, ensure_ascii=False))
        print(f"Report: {rep}")
    return 0


def cmd_compare(args):
    scenario = SCENARIOS[args.scenario]
    cfg, changes = _config(args)
    base = metrics.evaluate(scenario, simulate.run(scenario))
    variant = metrics.evaluate(scenario, simulate.run(scenario, cfg, changes))
    print(f"Scenario: {scenario.name}\nVariant: {_describe(args)}\n")
    print(metrics.format_comparison(base, variant, labels=("default", "variant")))
    return 0


def cmd_estimators(args):
    from dataclasses import replace

    from kestrel.fc.estimator import ESTIMATORS

    scenario = SCENARIOS[args.scenario]
    cfg, changes = _config(args)
    if not any(i.startswith("sensors.model=") for i in (args.set or [])):
        cfg = replace(cfg, sensors=replace(cfg.sensors, model="realistic"))
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    logs, results = {}, {}
    for name in ESTIMATORS:
        logs[name] = simulate.run(scenario, replace(cfg, fc_estimator=name), changes)
        results[name] = metrics.evaluate(scenario, logs[name])
    print(f"Scenario: {scenario.name}, {cfg.sensors.model} sensors, seed {cfg.sensors.seed}")
    print("('ideal' reads the true attitude and the raw position sensors: a reference.)\n")
    print(metrics._estimation_table({n: r["Estimation"] for n, r in results.items()}))
    print()
    print(metrics.format_flight_table(results))
    png = plots.plot_estimators({n: lg for n, lg in logs.items() if n != "ideal"},
                                out / f"{scenario.name}_estimators.png",
                                title=f"Kestrel: {scenario.name}, estimate minus truth "
                                      f"({cfg.sensors.model} sensors)")
    print(f"\nPlot: {png}")
    return 0


def cmd_list(args):
    print("Scenarios:")
    for name, sc in SCENARIOS.items():
        print(f"  {name:14s} {sc.description}")
    print("\nParameters (--set KEY=VALUE from the start, --at T:KEY=VALUE in flight).")
    print("Vectors are roll,pitch,yaw (position.*: x,y,z). vehicle.* is the true vehicle;"
          " the FC is not told.")
    for key, value in all_keys().items():
        print(f"  {key:28s} {value}")
    return 0


def cmd_tune(args):
    from kestrel.tools import tune

    try:
        tune.main(SCENARIOS[args.scenario])
    except RuntimeError as e:
        print(f"kestrel tune: {e}", file=sys.stderr)
        return 1
    return 0


def _stop(signum, frame):
    raise KeyboardInterrupt


def cmd_live(args):
    import signal
    import time
    import webbrowser

    from kestrel import live
    from kestrel.tools.tune import set_args

    try:
        server = live.LiveServer(args.port, apply_overrides(RunConfig(), args.set or []))
    except OSError as e:
        print(f"kestrel live: cannot listen on port {args.port}: {e}", file=sys.stderr)
        return 1
    # Stop cleanly on Ctrl+C and on kill (SIGTERM), also when started in the background.
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    server.start()
    print(f"Kestrel live: {server.url}   (Ctrl+C to stop)", flush=True)
    if not args.no_browser:
        webbrowser.open(server.url)
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
    items = set_args(server.sim.cfg)
    if items:
        print("\nYour tuning, to reproduce it:\n  uv run kestrel run "
              + " ".join(f"--set {i}" for i in items))
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(prog="kestrel", description="Kestrel quadrotor simulator")
    sub = parser.add_subparsers(dest="command", required=True)

    def scenario_args(p):
        p.add_argument("--scenario", choices=sorted(SCENARIOS), default="basic_steps")
        p.add_argument("--set", action="append", metavar="KEY=VALUE",
                       help="override from the start, e.g. rate.kp=20,20,8 (repeatable)")
        p.add_argument("--at", action="append", metavar="T:KEY=VALUE",
                       help="change in flight at T seconds, e.g. 4.5:rate.kd=0 (repeatable)")

    p_run = sub.add_parser("run", help="run a scenario, print metrics, write plot and viewer")
    scenario_args(p_run)
    p_run.add_argument("--out", default="out", help="output directory (default: out)")
    p_run.add_argument("--json", action="store_true", help="also write a JSON metric report")
    p_run.set_defaults(func=cmd_run)

    p_cmp = sub.add_parser("compare", help="run a scenario with default and changed parameters")
    scenario_args(p_cmp)
    p_cmp.set_defaults(func=cmd_compare)

    p_tune = sub.add_parser("tune", help="interactive tuning window with sliders")
    p_tune.add_argument("--scenario", choices=sorted(SCENARIOS), default="basic_steps")
    p_tune.set_defaults(func=cmd_tune)

    p_live = sub.add_parser("live", help="fly in real time from the browser (keyboard/gamepad)")
    p_live.add_argument("--port", type=int, default=8765, help="local port (default: 8765)")
    p_live.add_argument("--no-browser", action="store_true", help="do not open a browser")
    p_live.add_argument("--set", action="append", metavar="KEY=VALUE",
                        help="start with this parameter changed (repeatable)")
    p_live.set_defaults(func=cmd_live)

    p_est = sub.add_parser("estimators",
                           help="fly a scenario with every estimator and compare them")
    scenario_args(p_est)
    p_est.add_argument("--out", default="out", help="output directory (default: out)")
    p_est.set_defaults(func=cmd_estimators)

    p_list = sub.add_parser("list", help="list scenarios and tunable parameters")
    p_list.set_defaults(func=cmd_list)

    args = parser.parse_args(argv)
    if args.command == "compare" and not (args.set or args.at):
        parser.error("compare needs at least one --set or --at")
    try:
        return args.func(args)
    except ValueError as e:
        parser.error(str(e))


if __name__ == "__main__":
    sys.exit(main())
