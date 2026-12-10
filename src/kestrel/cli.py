"""Command line interface.

    kestrel                                   (the studio: everything below, in the browser)
    kestrel run --scenario basic_steps [--set KEY=VALUE ...] [--at T:KEY=VALUE ...] [--json]
    kestrel compare --scenario basic_steps --set attitude.kp=8,8,2.8
    kestrel list
    kestrel tune --scenario basic_steps       (interactive sliders, needs a desktop)
    kestrel live [--port 8765] [--no-browser] (fly in real time from the browser)
    kestrel estimators --scenario hover_hold  (every estimator with realistic sensors)
    kestrel lab altitude|stand [--fc mine|ref|both] [--noise]   (grade your own controller)

--set applies from the start of the flight, --at at time T (seconds) in flight.
"""

import argparse
import shutil
import sys
import time
from pathlib import Path

from kestrel import jobs
from kestrel.scenarios import SCENARIOS
from kestrel.tools.overrides import RunConfig, all_keys, apply_overrides, parse_change
from kestrel.tools.param_help import GROUPS, HELP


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
    report = {"scenario": scenario.name, "set": args.set or [], "at": args.at or []} \
        if args.json else None
    res = jobs.run_job(scenario, cfg, changes, Path(args.out), json_report=report)
    print(f"Scenario: {scenario.name}: {scenario.description}")
    if args.set or args.at:
        print("Overrides: " + _describe(args))
    print()
    print(res.report)
    print()
    for title, path in res.files.items():
        print(f"{title + ':':22s} {path}")
    return 0


def cmd_compare(args):
    scenario = SCENARIOS[args.scenario]
    cfg, changes = _config(args)
    print(f"Scenario: {scenario.name}\nVariant: {_describe(args)}\n")
    print(jobs.compare_job(scenario, cfg, changes).report)
    return 0


def cmd_estimators(args):
    from dataclasses import replace

    scenario = SCENARIOS[args.scenario]
    cfg, changes = _config(args)
    if not any(i.startswith("sensors.model=") for i in (args.set or [])):
        cfg = replace(cfg, sensors=replace(cfg.sensors, model="realistic"))
    res = jobs.estimators_job(scenario, cfg, changes, Path(args.out))
    print(f"Scenario: {scenario.name}\n")
    print(res.report)
    for title, path in res.files.items():
        print(f"\n{title}: {path}")
    return 0


def cmd_list(args):
    print("Scenarios:")
    for name, sc in SCENARIOS.items():
        print(f"  {name:14s} {sc.description}")
    print("\nParameters (--set KEY=VALUE from the start, --at T:KEY=VALUE in flight).")
    print("Vectors are roll,pitch,yaw (position.*: x,y,z); one value sets all three.")
    print("Easier: run `uv run kestrel` and change them in the browser.")
    group = None
    for key, value in all_keys().items():
        g = key.split(".", 1)[0]
        if g != group:
            group = g
            print(f"\n  {GROUPS[g]}")
        if isinstance(value, tuple):
            value = ",".join(f"{v:g}" for v in value)
        print(f"    {key:30s} {value!s:16s} {HELP[key]}")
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


def _serve(port, config, page, no_browser, name):
    import signal
    import time
    import webbrowser

    from kestrel.app import AppServer
    from kestrel.tools.tune import set_args

    try:
        server = AppServer(port, config)
    except OSError as e:
        print(f"kestrel: cannot listen on port {port}: {e}", file=sys.stderr)
        return 1
    # Stop cleanly on Ctrl+C and on kill (SIGTERM), also when started in the background.
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    server.start()
    url = server.url.rstrip("/") + page
    print(f"Kestrel {name}: {url}   (Ctrl+C to stop)", flush=True)
    if not no_browser:
        webbrowser.open(url)
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
    items = set_args(server.sim.cfg)
    if items:
        print("\nYour live tuning, to reproduce it:\n  uv run kestrel run "
              + " ".join(f"--set {i}" for i in items))
    return 0


def cmd_ui(args):
    return _serve(args.port, RunConfig(), "/", args.no_browser, "studio")


def cmd_live(args):
    return _serve(args.port, apply_overrides(RunConfig(), args.set or []), "/live",
                  args.no_browser, "live")


LABS = {
    # name: (lab module, student module, student class, reference class)
    "altitude": ("kestrel.lab.altitude", "kestrel.student.altitude", "AltitudeController",
                 "RefAltitudeController"),
    "stand": ("kestrel.lab.stand", "kestrel.student.stand", "StandController",
              "RefStandController"),
}


def cmd_lab(args):
    import importlib

    from kestrel.lab import reference

    lab_mod, student_mod, student_cls, ref_cls = LABS[args.name]
    lab = importlib.import_module(lab_mod)
    known = lab.known()

    def mine():
        # reload, so an edited file is picked up without restarting anything
        mod = importlib.reload(importlib.import_module(student_mod))
        return getattr(mod, student_cls)(**known)

    makers = {"mine": mine, "ref": lambda: getattr(reference, ref_cls)(**known)}
    names = ["mine", "ref"] if args.fc == "both" else [args.fc]
    logs, labels = {}, {}
    for name in names:
        controller = makers[name]()
        settings = lab.describe(controller)
        logs[name] = lab.run(controller, noise=args.noise)
        checks = lab.grade(logs[name])
        score = f"{sum(c.passed for c in checks)}/{len(checks)}"
        who = "yours" if name == "mine" else "reference"
        labels[name] = f"{who}: {settings}  ({score} checks)"
        print(f"\n{who} ({settings}){' with noisy measurements' if args.noise else ''}:")
        print(lab.format_grade(checks))

    # Always the same folder, wherever the command is run from.
    out = Path(args.out) if args.out else _project_root() / "out" / "lab"
    history = out / "history"
    history.mkdir(parents=True, exist_ok=True)
    now = time.localtime()
    subtitle = time.strftime("%Y-%m-%d %H:%M:%S", now) + ("   noisy measurements"
                                                          if args.noise else "")
    latest = out / f"{args.name}.png"
    copy = history / time.strftime(f"{args.name}_%Y%m%d-%H%M%S.png", now)
    lab.plot(logs, latest, labels, subtitle)
    shutil.copyfile(latest, copy)
    for old in sorted(history.glob(f"{args.name}_*.png"))[:-30]:      # keep the last 30
        old.unlink()
    print(f"\nplot:   {latest.resolve()}\ncopy:   {copy.resolve()}")
    return 0


def _project_root() -> Path:
    """The folder with pyproject.toml (the repository), else the current folder."""
    here = Path(__file__).resolve().parents[2]
    return here if (here / "pyproject.toml").exists() else Path.cwd()


def main(argv=None):
    parser = argparse.ArgumentParser(prog="kestrel", description="Kestrel quadrotor simulator")
    parser.add_argument("--port", type=int, default=8765, help="studio port (default: 8765)")
    parser.add_argument("--no-browser", action="store_true", help="do not open a browser")
    sub = parser.add_subparsers(dest="command")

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

    p_ui = sub.add_parser("ui", help="open the studio in the browser (same as plain `kestrel`)")
    p_ui.add_argument("--port", type=int, default=8765, help="local port (default: 8765)")
    p_ui.add_argument("--no-browser", action="store_true", help="do not open a browser")
    p_ui.set_defaults(func=cmd_ui)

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

    p_lab = sub.add_parser("lab", help="training labs: write your own controller in "
                                       "src/kestrel/student/ and grade it")
    p_lab.add_argument("name", choices=sorted(LABS), help="which lab")
    p_lab.add_argument("--fc", choices=["mine", "ref", "both"], default="mine",
                       help="whose controller flies: yours (default), the reference, or both")
    p_lab.add_argument("--noise", action="store_true", help="noisy altitude and velocity")
    p_lab.add_argument("--out", help="output directory (default: out/lab in the project folder)")
    p_lab.set_defaults(func=cmd_lab)

    p_list = sub.add_parser("list", help="list scenarios and tunable parameters")
    p_list.set_defaults(func=cmd_list)

    args = parser.parse_args(argv)
    if args.command is None:                  # plain `kestrel`: open the studio
        return cmd_ui(args)
    if args.command == "compare" and not (args.set or args.at):
        parser.error("compare needs at least one --set or --at")
    try:
        return args.func(args)
    except ValueError as e:
        parser.error(str(e))


if __name__ == "__main__":
    sys.exit(main())
