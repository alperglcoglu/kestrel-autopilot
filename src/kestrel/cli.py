"""Command line: ``kestrel run --scenario basic_steps``."""

import argparse
import sys
from pathlib import Path

from kestrel import simulate
from kestrel.scenarios import SCENARIOS
from kestrel.tools import export_viewer, metrics, plots


def cmd_run(args):
    scenario = SCENARIOS[args.scenario]
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    log = simulate.run(scenario)

    print(f"Scenario: {args.scenario}\n")
    print(metrics.format_table(scenario.step_tests(log)))
    print()

    png = plots.plot_overview(log, out / f"{args.scenario}.png",
                              markers=scenario.DISTURBANCE_TIMES)
    data = export_viewer.log_to_viewer_data(log)
    js = export_viewer.write_json(data, out / f"{args.scenario}_log.json")
    html = export_viewer.write_viewer(data, out / "viewer.html", events=scenario.EVENTS)
    print(f"Plot:   {png}\nLog:    {js}\nViewer: {html}")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(prog="kestrel", description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    p_run = sub.add_parser("run", help="run a scenario, print metrics, write plot and viewer")
    p_run.add_argument("--scenario", choices=sorted(SCENARIOS), default="basic_steps")
    p_run.add_argument("--out", default="out", help="output directory (default: out)")
    p_run.set_defaults(func=cmd_run)
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
