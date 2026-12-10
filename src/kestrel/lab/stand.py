"""Lab 2: the single-axis test stand.

The vehicle is mounted on a bar through its centre of mass, along the body x axis
(forward). It can only roll: tilt its left side up or down. The controller sees
the roll angle and the roll rate (a gyro) and commands two numbers: the thrust of
the left motor pair and of the right motor pair.

Physics (same vehicle as the full simulator, X frame):

    Ixx * phi'' = (F_left - F_right) * d  -  b * phi'  +  disturbance torques
    d = arm_length * sin(45 deg)      lever arm of each side about the bar
    each side follows its command with a first-order lag (tau_motor), 0 .. 2 * f_max

Positive roll = left side up (body x forward, y left, z up). Angles in radians.

Scenario (16 s): targets +20 deg (t = 1 s), -20 deg (4 s), 0 (7 s); a sharp
torque kick at 9 s; at 11 s a 50 g weight is clipped to the end of a left arm,
the controller is not told. As in flight, left + right must stay at the hover
thrust (m * g), so the drone would neither climb nor sink while it rolls.
"""

import math
from dataclasses import dataclass, field

import numpy as np

from kestrel.lab.common import Check, format_grade  # noqa: F401
from kestrel.lab.common import describe as _describe
from kestrel.sim.params import VehicleParams

G = 9.81
DT_PHYS = 0.0005                # physics step (s)
DT_CTRL = 0.001                 # controller step (s): 1 kHz, like the rate loop of the FC
DURATION = 16.0
DEG = math.pi / 180
STEPS = ((1.0, 20 * DEG), (4.0, -20 * DEG), (7.0, 0.0))     # (time, target roll)
KICK_T, KICK_DUR, KICK_TORQUE = 9.0, 0.05, 0.4               # s, s, N m (pushes the left side down)
WEIGHT_T, WEIGHT_KG = 11.0, 0.05                             # clipped to a left arm
FRICTION = 0.002                                             # bearing, N m s
ANGLE_NOISE, RATE_NOISE = 0.3 * DEG, 0.02                    # 1-sigma with --noise
KNOWN_FIELDS = ("inertia", "arm", "max_side_thrust", "hover_thrust")
TOTAL_TOL = 0.5                 # N: allowed mean |left + right - hover thrust|


def lever_arm(v: VehicleParams) -> float:
    return v.arm_length * math.sin(math.pi / 4)


def known() -> dict:
    """What the flight controller knows about the stand."""
    v = VehicleParams()
    return dict(inertia=float(v.inertia[0, 0]), arm=lever_arm(v), max_side_thrust=2 * v.f_max,
                hover_thrust=v.mass * G)


def target_at(t: float) -> float:
    a = 0.0
    for t0, a0 in STEPS:
        if t >= t0:
            a = a0
    return a


@dataclass
class StandWorld:
    """The true roll motion on the stand."""

    vehicle: VehicleParams = field(default_factory=VehicleParams)
    phi: float = 0.0            # roll angle (rad)
    p: float = 0.0              # roll rate (rad/s)
    left: float = 0.0           # actual thrust of the left pair (N)
    right: float = 0.0          # actual thrust of the right pair (N)
    weight: float = 0.0         # kg clipped to the end of a left arm

    def step(self, dt: float, left_cmd: float, right_cmd: float, kick: float = 0.0) -> None:
        v = self.vehicle
        top = 2 * v.f_max
        lc, rc = min(max(left_cmd, 0.0), top), min(max(right_cmd, 0.0), top)
        self.left += (lc - self.left) * dt / v.tau_motor
        self.right += (rc - self.right) * dt / v.tau_motor
        d = lever_arm(v)
        # the weight hangs at the left arm tip: it pulls the left side down
        gravity = -self.weight * G * d * math.cos(self.phi)
        torque = (self.left - self.right) * d - FRICTION * self.p + gravity + kick
        inertia = v.inertia[0, 0] + self.weight * d * d
        self.p += torque / inertia * dt
        self.phi += self.p * dt


def run(controller, noise: bool = False, seed: int = 1) -> dict:
    """Fly the scenario with ``controller.update(dt, target, angle, rate) -> (left, right)``."""
    world = StandWorld()
    rng = np.random.default_rng(seed)
    n_ctrl = round(DT_CTRL / DT_PHYS)
    n = round(DURATION / DT_PHYS)
    keys = ("t", "phi", "p", "target", "left_cmd", "right_cmd", "left", "right")
    log = {k: [] for k in keys}
    lc = rc = 0.0
    for i in range(n):
        t = i * DT_PHYS
        if t >= WEIGHT_T:
            world.weight = WEIGHT_KG
        kick = -KICK_TORQUE if KICK_T <= t < KICK_T + KICK_DUR else 0.0
        target = target_at(t)
        if i % n_ctrl == 0:
            angle, rate = world.phi, world.p
            if noise:
                angle += rng.normal(0, ANGLE_NOISE)
                rate += rng.normal(0, RATE_NOISE)
            out = controller.update(DT_CTRL, target, angle, rate)
            try:
                lc, rc = (float(x) for x in out)
            except (TypeError, ValueError):
                raise ValueError("update() must return two numbers: (left, right) thrust in N, "
                                 f"got {out!r}") from None
            if not (np.isfinite(lc) and np.isfinite(rc)):
                raise ValueError(f"update() returned {out!r} at t = {t:.3f} s")
        world.step(DT_PHYS, lc, rc, kick)
        if abs(world.phi) > math.pi / 2:          # the stand's end stops
            world.phi = math.copysign(math.pi / 2, world.phi)
            world.p = 0.0
        if i % 10 == 0:                           # log at 200 Hz
            for k, val in zip(keys, (t, world.phi, world.p, target, lc, rc, world.left,
                                     world.right), strict=True):
                log[k].append(val)
    return {k: np.array(v) for k, v in log.items()}


# --- grading

def grade(log: dict) -> list[Check]:
    from kestrel.tools.metrics import step_response

    t, phi = log["t"], log["phi"] / DEG
    checks = []
    starts = [0.0] + [a / DEG for _, a in STEPS[:-1]]
    ends = [t0 for t0, _ in STEPS[1:]] + [KICK_T]
    for (t0, a1), a0, t1 in zip(STEPS, starts, ends, strict=True):
        a1 /= DEG
        name = f"{a0:+.0f} -> {a1:+.0f} deg"
        start = phi[np.searchsorted(t, t0)]
        if abs(start - a0) > 0.2 * abs(a1 - a0):
            for what in ("gets there", "overshoot < 10 %", "settles"):
                checks.append(Check(f"{name}: {what}", False, f"started at {start:+.1f} deg",
                                    "Fix the previous step first."))
            continue
        rise, over, settle, _ = step_response(t, phi, a0, a1, t0, t1, band=0.05)
        arrived = bool(np.isfinite(rise))
        checks.append(Check(f"{name}: gets there (rise < 0.5 s)", arrived and rise < 0.5,
                            f"{rise:.2f} s" if arrived else "never",
                            "Too slow, or no torque at all: is the left/right difference "
                            "pointing the right way?"))
        checks.append(Check(f"{name}: overshoot < 10 %", arrived and over < 10.0,
                            f"{over:.1f} %" if arrived else "did not get there",
                            "Too much overshoot: brake earlier (rate) or push less."))
        checks.append(Check(f"{name}: settles within 5 % in < 1 s",
                            np.isfinite(settle) and settle < 1.0,
                            f"{settle:.2f} s" if np.isfinite(settle) else "never",
                            "Still moving or oscillating: look at the plot."))

    m = (t >= KICK_T) & (t < WEIGHT_T)
    dev = float(np.abs(phi[m]).max())
    back = m & (t >= KICK_T + 1.0)
    late = float(np.abs(phi[back]).max())
    checks.append(Check("kick: knocked off by < 10 deg", dev < 10.0, f"{dev:.1f} deg",
                        "React harder to the rate the kick causes."))
    checks.append(Check("kick: back within 1 deg after 1 s", late < 1.0, f"{late:.2f} deg",
                        "Slow to recover, or oscillating after the kick."))
    end = t >= DURATION - 1.0
    err = float(np.mean(np.abs(phi[end] - log["target"][end] / DEG)))
    sag = float(np.abs(phi[t >= WEIGHT_T]).max())
    checks.append(Check("level again with the 50 g weight (< 0.5 deg)", err < 0.5,
                        f"{err:.2f} deg (tilted up to {sag:.1f} deg)",
                        "A steady tilt: the controller must learn the torque the weight "
                        "makes."))
    total = log["left_cmd"] + log["right_cmd"]
    hover = VehicleParams().mass * G
    off = float(np.mean(np.abs(total[t >= 0.5] - hover)))
    checks.append(Check("total thrust stays at hover (mean error < 0.5 N)", off < TOTAL_TOL,
                        f"{off:.2f} N",
                        "In flight, left + right must carry the weight, or the drone climbs or "
                        "sinks while it rolls. Share the torque between the two sides."))
    return checks


def describe(controller) -> str:
    return _describe(controller, KNOWN_FIELDS)


def plot(logs: dict[str, dict], fname, labels: dict[str, str] | None = None,
         subtitle: str = "") -> None:
    from matplotlib.figure import Figure

    labels = labels or {}
    fig = Figure(figsize=(10, 8), layout="constrained")
    ax1, ax2, ax3 = fig.subplots(3, 1, sharex=True)
    first = next(iter(logs.values()))
    ax1.plot(first["t"], first["target"] / DEG, "k--", lw=1, label="target")
    for name, log in logs.items():
        ax1.plot(log["t"], log["phi"] / DEG, label=labels.get(name, name))
        ax2.plot(log["t"], log["p"] / DEG, lw=0.8, label=f"roll rate ({name})")
        ax3.plot(log["t"], log["left_cmd"], lw=0.8, label=f"left ({name})")
        ax3.plot(log["t"], log["right_cmd"], lw=0.8, ls="--", label=f"right ({name})")
    top = 2 * VehicleParams().f_max
    ax3.axhline(top, color="grey", lw=0.8, ls=":", label="motor limit")
    ax3.axhline(0, color="grey", lw=0.8, ls=":")
    for ax in (ax1, ax2, ax3):
        ax.axvspan(KICK_T, KICK_T + KICK_DUR, color="tab:red", alpha=0.3)
        ax.axvline(WEIGHT_T, color="tab:purple", lw=0.8, alpha=0.7)
        ax.grid(alpha=0.3)
        ax.legend(loc="best", fontsize=8)
    ax1.set_ylabel("roll (deg)")
    ax2.set_ylabel("roll rate (deg/s)")
    ax3.set_ylabel("thrust per side (N)")
    ax3.set_ylim(-1, top + 1)
    ax3.set_xlabel("time (s)")
    fig.suptitle("Lab 2: test stand, roll only  (red = kick, purple = 50 g weight on the "
                 "left arm)" + (f"\n{subtitle}" if subtitle else ""), fontsize=11)
    fig.savefig(fname, dpi=110)
