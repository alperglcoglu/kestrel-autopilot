"""Live mode: the simulation runs in real time and you fly it from the browser.

    browser  --POST /input (sticks, ~50 Hz)-->  server  --queue-->  sim thread (1 kHz)
    browser  <--GET /stream (SSE, 50 Hz rows)--  server  <--rows--  sim thread

Only the standard library is used (http.server + threads). The server listens on
127.0.0.1 only, so it is not reachable from other machines.

Like ``simulate.run`` this module wires sim and fc together; the FC still only sees
SensorData and the sticks, and only returns MotorCommand.
"""

import json
import math
import queue
import threading
import time
from dataclasses import replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from kestrel.fc.flight_controller import FlightController
from kestrel.fc.manual import ManualMode, Sticks
from kestrel.rotations import q_to_euler
from kestrel.sim.dynamics import Quadrotor
from kestrel.sim.environment import Environment, ForcePulse, TorquePulse
from kestrel.sim.params import VehicleParams
from kestrel.sim.sensors import MODELS, make_sensors
from kestrel.simulate import apply_change, fc_config_from
from kestrel.tools.export_viewer import COLUMNS, TEMPLATE, _js, _num
from kestrel.tools.overrides import RunConfig, with_value
from kestrel.tools.tune import KNOBS as ALL_KNOBS

# Guidance only acts in MISSION mode, which live mode does not fly.
KNOBS = [k for k in ALL_KNOBS if not k.key.startswith("guidance.")]

FRAME_HZ = 50
MODES = {"angle": ManualMode.ANGLE, "position": ManualMode.POSITION}
GUST_N, GUST_S = 2.0, 0.5               # sideways push: force (N) and duration (s)
KICK_NM, KICK_S = 0.15, 0.1             # roll torque kick, as in hover_hold


class LiveSim:
    """The simulation, stepped from outside. No threads or clocks in here, so it is testable."""

    def __init__(self, config: RunConfig | None = None, dt: float = 0.001):
        self.dt = dt
        self.ticks_per_frame = int(round(1 / (FRAME_HZ * dt)))
        self.reset(config)

    def reset(self, config: RunConfig | None = None) -> None:
        self.cfg = config or getattr(self, "cfg", None) or RunConfig()
        self.env = Environment(disturbances=[])
        self.quad = Quadrotor(self.cfg.vehicle, self.env)
        self.sensors = make_sensors(self.cfg.sensors)
        nominal = replace(VehicleParams(), inertia=self.cfg.vehicle.inertia)
        self.fc = FlightController(fc_config_from(nominal, self.env, self.cfg.fc_mass),
                                   gains=self.cfg.gains, outer_div=self.cfg.fc_outer_div,
                                   estimator=self.cfg.fc_estimator)
        self.sticks = Sticks()
        self.mode = ManualMode.POSITION
        self.t = 0.0
        self.k = 0

    # --- inputs

    def set_sticks(self, roll=0.0, pitch=0.0, yaw=0.0, throttle=0.0) -> None:
        def clip(v):
            v = float(v)
            return 0.0 if not math.isfinite(v) else min(max(v, -1.0), 1.0)
        self.sticks = Sticks(clip(roll), clip(pitch), clip(yaw), clip(throttle))

    def set_mode(self, name: str) -> None:
        if name not in MODES:
            raise ValueError(f"unknown mode {name!r}; expected one of {sorted(MODES)}")
        self.mode = MODES[name]

    def set_knob(self, index: int, value: float) -> float:
        """Move tuning slider ``index`` (of KNOBS); returns the value now in effect."""
        if not 0 <= index < len(KNOBS):
            raise ValueError(f"no knob {index}")
        knob = KNOBS[index]
        value = float(value)
        if not math.isfinite(value):
            raise ValueError("value must be a finite number")
        value = min(max(value, knob.vmin), knob.vmax)
        self.cfg = knob.set(self.cfg, value)
        apply_change(knob.key, self.cfg, self.quad, self.fc, self.sensors)
        return knob.get(self.cfg)

    def set_sensors(self, model: str) -> None:
        """Switch between ideal and realistic sensors; restarts the flight (start-only setting)."""
        if model not in MODELS:
            raise ValueError(f"unknown sensor model {model!r}; expected one of {MODELS}")
        self.reset(with_value(self.cfg, "sensors.model", model))

    def disturb(self, kind: str) -> str:
        """Push the vehicle: a sideways gust (to its left) or a roll torque kick."""
        t = self.t
        if kind == "gust":
            yaw = q_to_euler(self.quad.q)[2]
            f = (-GUST_N * math.sin(yaw), GUST_N * math.cos(yaw), 0.0)
            d = ForcePulse(t, t + GUST_S, f, label=f"Gust {GUST_N:g} N")
        elif kind == "kick":
            d = TorquePulse(t, t + KICK_S, (KICK_NM, 0.0, 0.0), label="Torque kick")
        else:
            raise ValueError(f"unknown disturbance {kind!r}")
        # forget finished pulses so the list stays short in a long session
        self.env.disturbances[:] = [x for x in self.env.disturbances if x.t_end > t]
        self.env.disturbances.append(d)
        return d.label

    # --- stepping

    def step(self, n: int = 1) -> None:
        for _ in range(n):
            s = self.sensors.read(self.quad, self.t)
            cmd = self.fc.update_manual(self.dt, s, self.sticks, self.mode)
            self.quad.step(cmd.thrust, self.dt, self.t)
            self.k += 1
            self.t = self.k * self.dt

    def frame(self) -> list:
        """One viewer row (same 22 columns as export_viewer.COLUMNS)."""
        sp = self.fc.manual.sp
        if self.mode == ManualMode.POSITION:
            pos_sp = sp.position
            att_sp = q_to_euler(self.fc.pos_ctrl.q_sp)   # the tilt the position loop asks for
        else:
            pos_sp = (math.nan, math.nan, sp.position[2])
            att_sp = sp.attitude
        r = [self.t, *self.quad.pos, *self.quad.q, *self.quad.f,
             *np.degrees(q_to_euler(self.quad.q)), *np.degrees(att_sp), *pos_sp, -1]
        return [_num(v) for v in r]

    def info(self) -> dict:
        """Static facts and current knob values, sent to a browser when it connects."""
        return {"cols": COLUMNS, "f_max": float(self.cfg.vehicle.f_max), "hz": FRAME_HZ,
                "mode": self.mode.name.lower(), "sensors": self.cfg.sensors.model,
                "knobs": [{"label": k.label, "key": k.key, "min": k.vmin, "max": k.vmax,
                           "step": k.step, "value": k.get(self.cfg)} for k in KNOBS]}


class LiveServer:
    """Runs a LiveSim paced to wall-clock time and serves it over HTTP on 127.0.0.1."""

    def __init__(self, port: int = 8765, config: RunConfig | None = None):
        self.sim = LiveSim(config)
        self.lock = threading.Lock()
        self.clients: list[queue.Queue] = []
        self.stop = threading.Event()
        self.httpd = ThreadingHTTPServer(("127.0.0.1", port), _make_handler(self))
        self.httpd.daemon_threads = True
        self.port = self.httpd.server_address[1]
        self.thread = threading.Thread(target=self._run, name="kestrel-sim", daemon=True)

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.port}/"

    def start(self) -> None:
        self.thread.start()
        threading.Thread(target=self.httpd.serve_forever, name="kestrel-http",
                         daemon=True).start()

    def shutdown(self) -> None:
        self.stop.set()
        self.httpd.shutdown()
        self.httpd.server_close()
        for q in list(self.clients):
            _offer(q, None)                 # wake up stream handlers so they return

    def page(self) -> str:
        html = TEMPLATE.read_text(encoding="utf-8")
        return html.replace("/*LIVE*/null", _js({"stream": "/stream"}), 1)

    def broadcast(self, event: str, payload) -> None:
        msg = f"event: {event}\ndata: {json.dumps(payload, allow_nan=False)}\n\n".encode()
        for q in list(self.clients):
            _offer(q, msg)

    def _run(self) -> None:
        """Step the sim in 20 ms chunks, keeping sim time in step with wall time."""
        frame_dt = 1.0 / FRAME_HZ
        wall0, sim0 = time.monotonic(), self.sim.t
        while not self.stop.is_set():
            ahead = (self.sim.t - sim0) - (time.monotonic() - wall0)
            if ahead > 0:
                time.sleep(min(ahead, frame_dt))
                continue
            if ahead < -0.25:               # fell behind (slow machine, debugger): skip ahead
                wall0, sim0 = time.monotonic(), self.sim.t
            with self.lock:
                if self.sim.t < 1e-9:       # just reset: restart the clock
                    wall0, sim0 = time.monotonic(), 0.0
                self.sim.step(self.sim.ticks_per_frame)
                row = self.sim.frame()
            self.broadcast("row", row)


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


def _make_handler(live: LiveServer):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):     # keep the terminal quiet
            pass

        def _host_ok(self) -> bool:
            # Rejects pages that reach us through another host name (DNS rebinding).
            if self.headers.get("Host") in (f"127.0.0.1:{live.port}", f"localhost:{live.port}"):
                return True
            self._send(403, {"error": "forbidden host"})
            return False

        def _send(self, code: int, payload, ctype="application/json") -> None:
            body = payload.encode() if isinstance(payload, str) else json.dumps(payload).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if not self._host_ok():
                return
            if self.path == "/":
                self._send(200, live.page(), "text/html; charset=utf-8")
            elif self.path == "/stream":
                self._stream()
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
            # Plain forms from other sites cannot send JSON without a CORS preflight,
            # which we never answer: so only our own page can drive the sim.
            if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
                self._send(415, {"error": "expected application/json"})
                return
            try:
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(min(n, 4096)) or b"{}")
                if not isinstance(body, dict):
                    raise ValueError("expected a JSON object")
                with live.lock:
                    reply = self._apply(self.path, body)
            except (ValueError, TypeError, KeyError) as e:
                self._send(400, {"error": str(e)})
                return
            if reply is None:
                self._send(404, {"error": "not found"})
            else:
                self._send(200, reply)

        def _apply(self, path: str, b: dict):
            sim = live.sim
            if path == "/input":
                sim.set_sticks(b.get("roll", 0), b.get("pitch", 0), b.get("yaw", 0),
                               b.get("throttle", 0))
                return {"ok": True}
            if path == "/mode":
                sim.set_mode(str(b["mode"]))
                return {"ok": True, "mode": str(b["mode"])}
            if path == "/knob":
                return {"ok": True, "index": int(b["index"]),
                        "value": sim.set_knob(int(b["index"]), b["value"])}
            if path == "/sensors":
                sim.set_sensors(str(b["model"]))
                live.broadcast("reset", sim.info())
                return {"ok": True}
            if path == "/disturb":
                label = sim.disturb(str(b["kind"]))
                live.broadcast("event", {"t": sim.t, "label": label})
                return {"ok": True, "label": label}
            if path == "/reset":
                sim.reset(RunConfig() if b.get("defaults") else None)
                live.broadcast("reset", sim.info())
                return {"ok": True}
            return None

    return Handler

