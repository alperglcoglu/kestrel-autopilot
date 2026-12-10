"""Interactive tuning window: move a slider, the scenario re-runs, plots and metrics update.

The default run stays on the plots as a grey dashed reference. Each run prints the
equivalent ``kestrel run --set ...`` command so a good setting can be reproduced.

Needs a GUI matplotlib backend (Tk is bundled with the uv-managed Python on
Windows and macOS; on Linux install your distribution's python3-tk package).
"""

from dataclasses import dataclass

import numpy as np

from kestrel import simulate
from kestrel.tools import metrics
from kestrel.tools.overrides import RunConfig, all_keys, with_value


@dataclass(frozen=True)
class Knob:
    """One slider. ``axes`` selects which roll/pitch/yaw components it drives."""

    label: str
    key: str
    vmin: float
    vmax: float
    axes: tuple[int, ...] = ()              # empty for scalar keys
    step: float | None = None

    def get(self, cfg: RunConfig) -> float:
        v = all_keys(cfg)[self.key]
        return float(v[self.axes[0]]) if self.axes else float(v)

    def set(self, cfg: RunConfig, value: float) -> RunConfig:
        current = all_keys(cfg)[self.key]
        if self.axes:
            vec = list(current)
            for i in self.axes:
                vec[i] = float(value)
            value = tuple(vec)
        elif isinstance(current, int):
            value = int(round(value))
        return with_value(cfg, self.key, value)


RP, YAW, XY = (0, 1), (2,), (0, 1)
KNOBS = [
    Knob("cruise (m/s)", "guidance.cruise_speed", 0.2, 4),
    Knob("accel (m/s²)", "guidance.max_accel", 0.2, 10),
    Knob("pos kp  xy", "position.pos_kp", 0, 4, XY),
    Knob("vel kp  xy", "position.vel_kp", 0, 10, XY),
    Knob("vel ki  xy", "position.vel_ki", 0, 3, XY),
    Knob("rate kp  r/p", "rate.kp", 0, 60, RP),
    Knob("rate ki  r/p", "rate.ki", 0, 40, RP),
    Knob("rate kd  r/p", "rate.kd", 0, 1.5, RP),
    Knob("rate kp  yaw", "rate.kp", 0, 30, YAW),
    Knob("att kp  r/p", "attitude.kp", 0, 20, RP),
    Knob("att kp  yaw", "attitude.kp", 0, 10, YAW),
    Knob("alt kp", "altitude.kp", 0, 15),
    Knob("alt ki", "altitude.ki", 0, 5),
    Knob("alt kd", "altitude.kd", 0, 10),
    Knob("outer div", "fc.outer_div", 1, 40, step=1),
    Knob("FC mass (kg)", "fc.mass", 0.6, 1.6),
    Knob("true mass (kg)", "vehicle.mass", 0.6, 1.6),
]


def set_args(cfg: RunConfig) -> list[str]:
    """The --set items that turn the default configuration into cfg."""
    default, now = all_keys(RunConfig()), all_keys(cfg)
    items = []
    for key, value in now.items():
        if value != default[key]:
            txt = ",".join(f"{x:.4g}" for x in value) if isinstance(value, tuple) \
                else f"{value:.4g}"
            items.append(f"{key}={txt}")
    return items


class Tuner:
    def __init__(self, scenario, fig, debounce_ms=250):
        from matplotlib.widgets import Button, Slider

        self.scenario = scenario
        self.fig = fig
        self.cfg = RunConfig()
        self.base_log = simulate.run(scenario)
        self.base_results = metrics.evaluate(scenario, self.base_log)

        fig.set_size_inches(15, 9)
        self.ax = [fig.add_axes((0.05, 0.08 + i * 0.225, 0.56, 0.19)) for i in range(4)][::-1]
        self._build_plots()

        self.sliders = []
        top, h = 0.95, 0.034
        for i, k in enumerate(KNOBS):
            sax = fig.add_axes((0.74, top - i * h, 0.18, 0.025))
            s = Slider(sax, k.label, k.vmin, k.vmax, valinit=k.get(self.cfg),
                       valstep=k.step)
            s.on_changed(self._schedule)
            self.sliders.append(s)
        bax = fig.add_axes((0.74, top - len(KNOBS) * h - 0.01, 0.08, 0.035))
        self.reset_button = Button(bax, "Reset")
        self.reset_button.on_clicked(self._reset)

        self.metrics_text = fig.text(0.66, top - len(KNOBS) * h - 0.07, "",
                                     family="monospace", fontsize=8.5, va="top")
        self.status = fig.text(0.05, 0.97, "", fontsize=10)

        self.timer = fig.canvas.new_timer(interval=debounce_ms)
        self.timer.single_shot = True
        self.timer.add_callback(self.rerun)
        self.rerun()

    # --- plots

    def _build_plots(self):
        t, b, deg = self.base_log["t"], self.base_log, np.degrees
        az, arp, ayaw, af = self.ax
        grey = dict(color="0.6", ls="--", lw=1)
        sp = dict(color="k", ls=":", lw=0.8)

        # POSITION-mode scenarios also show x and y; ATTITUDE mode only z (x, y just drift)
        self.pos_axes = (0, 1, 2) if self.scenario.uses_position_mode else (2,)
        self.l_pos = []
        for i in self.pos_axes:
            c = ("C1", "C2", "C0")[i]
            az.plot(t, b["pos_sp"][:, i], **sp)
            az.plot(t, b["pos"][:, i], **grey)
            self.l_pos.append(az.plot(t, b["pos"][:, i], c, label="xyz"[i])[0])
        self.l_z = self.l_pos[-1]
        az.set_ylabel("Position (m)" if len(self.pos_axes) > 1 else "Altitude (m)")

        for i in (0, 1):
            arp.plot(t, deg(b["eul_sp"][:, i]), **sp)
            arp.plot(t, deg(b["eul"][:, i]), **grey)
        self.l_roll, = arp.plot(t, deg(b["eul"][:, 0]), "C0", label="roll")
        self.l_pitch, = arp.plot(t, deg(b["eul"][:, 1]), "C1", label="pitch")
        arp.set_ylabel("Roll / pitch (°)")

        ayaw.plot(t, deg(b["eul_sp"][:, 2]), **sp)
        ayaw.plot(t, deg(b["eul"][:, 2]), **grey)
        self.l_yaw, = ayaw.plot(t, deg(b["eul"][:, 2]), "C2", label="yaw")
        ayaw.set_ylabel("Yaw (°)")

        self.l_f = [af.plot(t, b["f"][:, i], f"C{i}", lw=1, label=f"M{i + 1}")[0]
                    for i in range(4)]
        af.set_ylabel("Motor force (N)")
        af.set_xlabel("Time (s)")

        for a in self.ax:
            a.grid(alpha=0.3)
            a.legend(loc="upper right", fontsize=8, ncol=4)
            for tm in self.scenario.disturbance_times():
                a.axvline(tm, color="r", alpha=0.2, lw=4)
        for a in self.ax[:-1]:
            a.tick_params(labelbottom=False)

    # --- interaction

    def _schedule(self, _value):
        self.cfg = self._config_from_sliders()
        self.status.set_text("…")
        self.timer.stop()
        self.timer.start()

    def _config_from_sliders(self) -> RunConfig:
        cfg = RunConfig()
        for k, s in zip(KNOBS, self.sliders, strict=True):
            cfg = k.set(cfg, s.val)
        return cfg

    def _reset(self, _event):
        for s in self.sliders:
            s.reset()

    def rerun(self):
        self.cfg = self._config_from_sliders()
        self.status.set_text("running…")
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

        log = simulate.run(self.scenario, self.cfg)
        results = metrics.evaluate(self.scenario, log)
        deg = np.degrees
        for i, line in zip(self.pos_axes, self.l_pos, strict=True):
            line.set_ydata(log["pos"][:, i])
        self.l_roll.set_ydata(deg(log["eul"][:, 0]))
        self.l_pitch.set_ydata(deg(log["eul"][:, 1]))
        self.l_yaw.set_ydata(deg(log["eul"][:, 2]))
        for i, line in enumerate(self.l_f):
            line.set_ydata(log["f"][:, i])
        for a in self.ax:
            a.relim()
            a.autoscale_view()

        self.metrics_text.set_text(self._metrics_table(results))
        args = set_args(self.cfg)
        cmd = "kestrel run" + "".join(f" --set {a}" for a in args)
        self.status.set_text(f"{self.scenario.name}   grey dashed = default   |   {cmd}")
        print(cmd, flush=True)
        self.fig.canvas.draw_idle()
        return results

    def _metrics_table(self, results) -> str:
        def ms(x):
            return "  —  " if np.isnan(x) else f"{x * 1000:5.0f}"

        def pct(x):
            return "  —  " if np.isnan(x) else f"{x:5.1f}"

        lines = ["               rise ms       overshoot %    settle ms",
                 "              def    now     def    now     def    now"]
        holds = []
        for name, r in results.items():
            b = self.base_results[name]
            if isinstance(r, metrics.MissionResult):
                def s(x):
                    return "  —  " if np.isnan(x) else f"{x:5.2f}"
                holds.append(f"{name[:12]:12s} lap s  {s(b.lap_time)} {s(r.lap_time)}   "
                             f"max xtrack cm {b.max_cross_track * 100:5.1f} "
                             f"{r.max_cross_track * 100:5.1f}")
                continue
            if isinstance(r, metrics.HoldResult):
                holds.append(f"{name[:12]:12s} max err cm  {b.max_error * 100:5.1f} "
                             f"{r.max_error * 100:5.1f}   final {b.final_error * 100:5.2f} "
                             f"{r.final_error * 100:5.2f}")
                continue
            lines.append(f"{name[:12]:12s} {ms(b.rise)} {ms(r.rise)}   "
                         f"{pct(b.overshoot)}  {pct(r.overshoot)}   "
                         f"{ms(b.settling)} {ms(r.settling)}")
        return "\n".join(lines + ([""] + holds if holds else []))


def main(scenario):
    import matplotlib.pyplot as plt

    if plt.get_backend().lower() in ("agg", "pdf", "svg", "ps", "cairo", "template"):
        raise RuntimeError(
            f"matplotlib backend '{plt.get_backend()}' cannot open a window. "
            "Run this on a desktop; on Linux install python3-tk.")
    fig = plt.figure()
    fig.canvas.manager.set_window_title(f"Kestrel tuner: {scenario.name}")
    tuner = Tuner(scenario, fig)          # keep a reference so the widgets stay alive
    plt.show()
    return tuner
