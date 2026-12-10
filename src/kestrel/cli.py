"""Command line interface.

    kestrel run --scenario basic_steps [--set rate.kp=20,20,8 ...] [--json]
    kestrel compare --scenario basic_steps --set attitude.kp=8,8,2.8
    kestrel list
"""

import argparse
import json
import sys
from pathlib import Path

from kestrel import simulate
from kestrel.fc.gains import Gains
from kestrel.scenarios import SCENARIOS
from kestrel.tools import export_viewer, metrics, plots
from kestrel.tools.overrides import apply_overrides, gain_keys


def _gains(args) -> Gains:
    return apply_overrides(Gains(), args.set or [])


def cmd_run(args):
    scenario = SCENARIOS[args.scenario]
    gains = _gains(args)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    log = simulate.run(scenario, gains=gains)
    results = metrics.evaluate(scenario, log)

    print(f"Scenario: {scenario.name}: {scenario.description}")
    if args.set:
        print("Gain overrides: " + ", ".join(args.set))
    print()
    print(metrics.format_report(results))
    print()

    stem = out / scenario.name
    png = plots.plot_overview(log, f"{stem}.png", markers=scenario.disturbance_times())
    data = export_viewer.log_to_viewer_data(log)
    js = export_viewer.write_json(data, f"{stem}_log.json")
    html = export_viewer.write_viewer(data, out / "viewer.html", events=scenario.events())
    print(f"Plot:   {png}\nLog:    {js}\nViewer: {html}")
    if args.json:
        report = {"scenario": scenario.name, "overrides": args.set or [],
                  "checks": metrics.to_dict(results)}
        rep = Path(f"{stem}_report.json")
        rep.write_text(json.dumps(report, indent=2, ensure_ascii=False))
        print(f"Report: {rep}")
    return 0


def cmd_compare(args):
    scenario = SCENARIOS[args.scenario]
    base = metrics.evaluate(scenario, simulate.run(scenario))
    variant = metrics.evaluate(scenario, simulate.run(scenario, gains=_gains(args)))
    print(f"Scenario: {scenario.name}\nVariant: {', '.join(args.set)}\n")
    print(metrics.format_comparison(base, variant, labels=("default", "variant")))
    return 0


def cmd_list(args):
    print("Scenarios:")
    for name, sc in SCENARIOS.items():
        print(f"  {name:14s} {sc.description}")
    print("\nGains (override with --set key=value; vectors are roll,pitch,yaw):")
    for key, value in gain_keys().items():
        print(f"  {key:28s} {value}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(prog="kestrel", description="Kestrel quadrotor simulator")
    sub = parser.add_subparsers(dest="command", required=True)

    def scenario_args(p, set_required=False):
        p.add_argument("--scenario", choices=sorted(SCENARIOS), default="basic_steps")
        p.add_argument("--set", action="append", metavar="LOOP.FIELD=VALUE",
                       required=set_required,
                       help="override a gain, e.g. rate.kp=20,20,8 (repeatable)")

    p_run = sub.add_parser("run", help="run a scenario, print metrics, write plot and viewer")
    scenario_args(p_run)
    p_run.add_argument("--out", default="out", help="output directory (default: out)")
    p_run.add_argument("--json", action="store_true", help="also write a JSON metric report")
    p_run.set_defaults(func=cmd_run)

    p_cmp = sub.add_parser("compare", help="run a scenario with default and overridden gains")
    scenario_args(p_cmp, set_required=True)
    p_cmp.set_defaults(func=cmd_compare)

    p_list = sub.add_parser("list", help="list scenarios and tunable gains")
    p_list.set_defaults(func=cmd_list)

    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except ValueError as e:
        parser.error(str(e))


if __name__ == "__main__":
    sys.exit(main())
