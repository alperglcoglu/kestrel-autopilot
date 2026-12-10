"""The local web app: `uv run kestrel` opens it in the browser.

    /               studio: pick a scenario, change any parameter, run, compare, see the plots
    /live           fly the simulation in real time (keyboard / gamepad), tune while flying
    /api/...        what the studio page calls (JSON)
    /live/...       what the live page calls: sticks in, a server-sent event stream out
    /files/...      plots, logs and 3D viewers of studio runs (out/studio/)

Only the standard library is used (http.server + threads). The server listens on
127.0.0.1 only. It also refuses requests whose Host is not 127.0.0.1/localhost (DNS
rebinding) and POST bodies that are not application/json (a page on another site
cannot send those without a CORS preflight, which is never answered).
"""

import json
import queue
import shutil
import threading
import time
from dataclasses import replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from kestrel import jobs
from kestrel.fc.estimator import ESTIMATORS
from kestrel.live import FRAME_HZ, LiveSim
from kestrel.scenarios import SCENARIOS
from kestrel.sim.sensors import MODELS
from kestrel.tools.export_viewer import TEMPLATE, _js
from kestrel.tools.overrides import (
    START_ONLY,
    RunConfig,
    all_keys,
    apply_overrides,
    parse_change,
)
from kestrel.tools.param_help import GROUPS, HELP

STUDIO_PAGE = Path(__file__).parent / "tools" / "studio_template.html"
KEEP_RUNS = 10                              # studio run folders kept on disk
MAX_BODY = 64 * 1024
TYPES = {".png": "image/png", ".html": "text/html; charset=utf-8",
         ".json": "application/json"}

# One click in the studio instead of a command to remember.
PRESETS = [
    {"title": "A plain flight", "kind": "run", "scenario": "basic_steps", "set": {}, "at": [],
     "text": "The reference: perfect sensors, angle steps without position control."},
    {"title": "Hold position through a kick and a gust", "kind": "run",
     "scenario": "hover_hold", "set": {}, "at": [],
     "text": "Position control holding (0, 0, 1 m)."},
    {"title": "Turn the damping off in flight", "kind": "run", "scenario": "basic_steps",
     "set": {}, "at": [{"t": 4.5, "key": "rate.kd", "value": "0"}],
     "text": "rate.kd = 0 at 4.5 s: watch the angle steps after it ring."},
    {"title": "Drop a payload", "kind": "run", "scenario": "hover_hold", "set": {},
     "at": [{"t": 8, "key": "vehicle.mass", "value": "0.8"}],
     "text": "The true mass drops to 0.8 kg at 8 s and the FC is not told."},
    {"title": "FC believes the wrong mass", "kind": "compare", "scenario": "hover_hold",
     "set": {"fc.mass": "1.2"}, "at": [],
     "text": "Compared with the default: how much the integrators make up for it."},
    {"title": "Realistic sensors, no estimator", "kind": "run", "scenario": "hover_hold",
     "set": {"sensors.model": "realistic"}, "at": [],
     "text": "Noise, bias, late GPS fed straight to the controllers: it oscillates."},
    {"title": "Same, without the GPS delay", "kind": "run", "scenario": "hover_hold",
     "set": {"sensors.model": "realistic", "sensors.gps_delay": "0"}, "at": [],
     "text": "The oscillation comes mostly from the 150 ms GPS delay."},
    {"title": "Realistic sensors + EKF", "kind": "run", "scenario": "square_route",
     "set": {"sensors.model": "realistic", "fc.estimator": "ekf"}, "at": [],
     "text": "The configuration to judge the controller by: the square route flies well again."},
    {"title": "Every estimator on the square", "kind": "estimators",
     "scenario": "square_route", "set": {}, "at": [],
     "text": "Complementary, Mahony and EKF against the truth (realistic sensors)."},
    {"title": "Textbook filters on a multirotor", "kind": "estimators",
     "scenario": "square_route", "set": {"estimator.acc_comp": "0"}, "at": [],
     "text": "Without acceleration compensation the simple filters fall apart."},
]


def _text(value) -> str:
    if isinstance(value, tuple):
        return ", ".join(f"{v:g}" for v in value)
    if isinstance(value, float):
        return f"{value:g}"
    return str(value)


def param_schema() -> list[dict]:
    """Every tunable parameter with its default, kind and help, for the studio form."""
    choices = {"sensors.model": list(MODELS), "fc.estimator": list(ESTIMATORS)}
    out = []
    for key, value in all_keys(RunConfig()).items():
        group = key.split(".", 1)[0]
        kind = ("choice" if key in choices else "vector" if isinstance(value, tuple)
                else "int" if isinstance(value, int) else "number")
        out.append({"key": key, "group": group, "group_title": GROUPS[group],
                    "default": _text(value), "kind": kind, "choices": choices.get(key),
                    "help": HELP[key], "start_only": key in START_ONLY})
    return out


def _items(body: dict) -> tuple[list[str], list[str]]:
    """Request JSON -> the --set and --at items of the equivalent command."""
    set_ = body.get("set") or {}
    at = body.get("at") or []
    if not isinstance(set_, dict) or not isinstance(at, list):
        raise ValueError("expected set: {key: value} and at: [{t, key, value}]")
    set_items = [f"{k}={str(v).replace(' ', '')}" for k, v in set_.items()]
    at_items = [f"{float(c['t']):g}:{c['key']}={str(c['value']).replace(' ', '')}" for c in at]
    return set_items, at_items


class LiveSession:
    """A LiveSim paced to wall-clock time. It only runs while a browser is watching."""

    def __init__(self, config: RunConfig | None = None):
        self.sim = LiveSim(config)
        self.lock = threading.Lock()
        self.clients: list[queue.Queue] = []
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name="kestrel-sim", daemon=True)

    def broadcast(self, event: str, payload) -> None:
        msg = f"event: {event}\ndata: {json.dumps(payload, allow_nan=False)}\n\n".encode()
        for q in list(self.clients):
            _offer(q, msg)

    def _run(self) -> None:
        """Step the sim in 20 ms chunks, keeping sim time in step with wall time."""
        frame_dt = 1.0 / FRAME_HZ
        wall0, sim0 = time.monotonic(), self.sim.t
        while not self.stop.is_set():
            if not self.clients:            # nobody watching: do not burn the CPU
                time.sleep(0.1)
                wall0, sim0 = time.monotonic(), self.sim.t
                continue
            ahead = (self.sim.t - sim0) - (time.monotonic() - wall0)
            if ahead > 0:
                time.sleep(min(ahead, frame_dt))
                continue
            if ahead < -0.25:               # fell behind (slow machine, a studio run): skip
                wall0, sim0 = time.monotonic(), self.sim.t
            with self.lock:
                if self.sim.t < 1e-9:       # just reset: restart the clock
                    wall0, sim0 = time.monotonic(), 0.0
                self.sim.step(self.sim.ticks_per_frame)
                row = self.sim.frame()
            self.broadcast("row", row)

    def command(self, name: str, b: dict):
        """Apply one POST /live/<name>; returns the JSON reply (None = unknown)."""
        sim = self.sim
        if name == "input":
            sim.set_sticks(b.get("roll", 0), b.get("pitch", 0), b.get("yaw", 0),
                           b.get("throttle", 0))
            return {"ok": True}
        if name == "mode":
            sim.set_mode(str(b["mode"]))
            return {"ok": True, "mode": str(b["mode"])}
        if name == "knob":
            return {"ok": True, "index": int(b["index"]),
                    "value": sim.set_knob(int(b["index"]), b["value"])}
        if name == "sensors":
            sim.set_sensors(str(b["model"]))
        elif name == "disturb":
            label = sim.disturb(str(b["kind"]))
            self.broadcast("event", {"t": sim.t, "label": label})
            return {"ok": True, "label": label}
        elif name == "reset":
            sim.reset(RunConfig() if b.get("defaults") else None)
        elif name == "start":                # from the studio: fly with these settings
            set_items, _ = _items(b)
            sim.reset(apply_overrides(RunConfig(), set_items))
        else:
            return None
        self.broadcast("reset", sim.info())
        return {"ok": True}


class AppServer:
    def __init__(self, port: int = 8765, config: RunConfig | None = None,
                 out: Path | str = "out/studio"):
        self.live = LiveSession(config)
        self.out = Path(out)
        self.job_lock = threading.Lock()
        self.run_no = max((int(p.name[4:]) for p in self.out.glob("run-*")
                           if p.name[4:].isdigit()), default=0)
        self.httpd = ThreadingHTTPServer(("127.0.0.1", port), _make_handler(self))
        self.httpd.daemon_threads = True
        self.port = self.httpd.server_address[1]

    @property
    def sim(self) -> LiveSim:
        return self.live.sim

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.port}/"

    def start(self) -> None:
        self.live.thread.start()
        threading.Thread(target=self.httpd.serve_forever, name="kestrel-http",
                         daemon=True).start()

    def shutdown(self) -> None:
        self.live.stop.set()
        self.httpd.shutdown()
        self.httpd.server_close()
        for q in list(self.live.clients):
            _offer(q, None)                 # wake up stream handlers so they return

    # --- pages

    def live_page(self) -> str:
        html = TEMPLATE.read_text(encoding="utf-8")
        return html.replace("/*LIVE*/null", _js({"stream": "/live/stream", "base": "/live"}), 1)

    def studio_page(self) -> str:
        return STUDIO_PAGE.read_text(encoding="utf-8")

    def state(self) -> dict:
        return {"scenarios": [{"name": n, "description": s.description,
                               "duration": s.duration} for n, s in SCENARIOS.items()],
                "params": param_schema(), "presets": PRESETS}

    # --- studio jobs

    def run(self, b: dict) -> dict:
        kind = str(b.get("kind", "run"))
        name = str(b.get("scenario", ""))
        if kind not in ("run", "compare", "estimators"):
            raise ValueError(f"unknown job {kind!r}")
        if name not in SCENARIOS:
            raise ValueError(f"unknown scenario {name!r}")
        set_items, at_items = _items(b)
        cfg = apply_overrides(RunConfig(), set_items)
        changes = tuple(parse_change(item, cfg) for item in at_items)
        if kind == "compare" and not (set_items or at_items):
            raise ValueError("Compare needs at least one change: edit a parameter first.")
        scenario = SCENARIOS[name]
        with self.job_lock:
            self.run_no += 1
            folder = self.out / f"run-{self.run_no}"
            t0 = time.perf_counter()
            if kind == "run":
                res = jobs.run_job(scenario, cfg, changes, folder)
            elif kind == "compare":
                res = jobs.compare_job(scenario, cfg, changes)
            else:
                if "sensors.model" not in (b.get("set") or {}):
                    cfg = replace(cfg, sensors=replace(cfg.sensors, model="realistic"))
                res = jobs.estimators_job(scenario, cfg, changes, folder)
            seconds = time.perf_counter() - t0
            self._prune()
        files = [{"title": t, "url": "/files/" + p.relative_to(self.out).as_posix(),
                  "type": p.suffix[1:]} for t, p in res.files.items()]
        return {"ok": True, "report": res.report, "files": files, "seconds": round(seconds, 1),
                "command": jobs.command_line(kind, name, set_items, at_items)}

    def _prune(self) -> None:
        runs = sorted((p for p in self.out.glob("run-*") if p.name[4:].isdigit()),
                      key=lambda p: int(p.name[4:]))
        for old in runs[:-KEEP_RUNS]:
            shutil.rmtree(old, ignore_errors=True)

    def file(self, rel: str) -> Path | None:
        """A file of a studio run, or None if it is not one (no escaping out/studio)."""
        root = self.out.resolve()
        p = (root / rel).resolve()
        if p.is_relative_to(root) and p.is_file() and p.suffix in TYPES:
            return p
        return None


def _offer(q: queue.Queue, msg) -> None:
    """Put without blocking; a slow browser loses its oldest frames, not the sim's time."""
    while True:
        try:
            q.put_nowait(msg)
            return
        except queue.Full:
            try:
                q.get_nowait()
            except queue.Empty:
                pass


def _make_handler(app: AppServer):
    live = app.live

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):     # keep the terminal quiet
            pass

        def _host_ok(self) -> bool:
            if self.headers.get("Host") in (f"127.0.0.1:{app.port}", f"localhost:{app.port}"):
                return True
            self._send(403, {"error": "forbidden host"})
            return False

        def _send(self, code: int, payload, ctype="application/json") -> None:
            if isinstance(payload, bytes):
                body = payload
            elif isinstance(payload, str):
                body = payload.encode()
            else:
                body = json.dumps(payload).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if not self._host_ok():
                return
            path = self.path.split("?", 1)[0]
            if path == "/":
                self._send(200, app.studio_page(), "text/html; charset=utf-8")
            elif path == "/live":
                self._send(200, app.live_page(), "text/html; charset=utf-8")
            elif path == "/live/stream":
                self._stream()
            elif path == "/api/state":
                self._send(200, app.state())
            elif path.startswith("/files/"):
                f = app.file(path[len("/files/"):])
                if f is None:
                    self._send(404, {"error": "not found"})
                else:
                    self._send(200, f.read_bytes(), TYPES[f.suffix])
            else:
                self._send(404, {"error": "not found"})

        def _stream(self):
            q: queue.Queue = queue.Queue(maxsize=100)
            with live.lock:
                info = live.sim.info()
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            try:
                self.wfile.write(f"event: hello\ndata: {json.dumps(info)}\n\n".encode())
                self.wfile.flush()
                live.clients.append(q)
                while not live.stop.is_set():
                    try:
                        msg = q.get(timeout=1.0)
                    except queue.Empty:
                        msg = b": keep-alive\n\n"
                    if msg is None:
                        break
                    self.wfile.write(msg)
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass                        # browser tab closed
            finally:
                if q in live.clients:
                    live.clients.remove(q)

        def do_POST(self):
            if not self._host_ok():
                return
            if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
                self._send(415, {"error": "expected application/json"})
                return
            try:
                n = int(self.headers.get("Content-Length", 0))
                if n > MAX_BODY:
                    raise ValueError("request too large")
                body = json.loads(self.rfile.read(n) or b"{}")
                if not isinstance(body, dict):
                    raise ValueError("expected a JSON object")
                if self.path == "/api/run":
                    reply = app.run(body)
                elif self.path.startswith("/live/"):
                    with live.lock:
                        reply = live.command(self.path[len("/live/"):], body)
                else:
                    reply = None
            except (ValueError, TypeError, KeyError) as e:
                self._send(400, {"error": str(e)})
                return
            if reply is None:
                self._send(404, {"error": "not found"})
            else:
                self._send(200, reply)

    return Handler
