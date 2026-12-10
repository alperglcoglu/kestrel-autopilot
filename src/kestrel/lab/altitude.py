"""Lab 1: altitude only.

The vehicle can only move up and down. The controller sees the altitude and the
vertical velocity and commands one number: the total thrust of the four motors.
No angles, no matrices: this is where a PID controller is learned.

Physics (same vehicle as the full simulator):

    m * z'' = T - m * g - m * drag * z'
    T follows the command with a first-order lag (tau_motor), limited to [0, 4 * f_max]
    the ground holds the vehicle at z = 0 until the thrust lifts it

Scenario (20 s): on the ground, then targets 1 m (t = 1 s), 2 m (6 s), 1 m (11 s).
At 14 s a 0.3 kg payload is hooked on; the controller is not told.
"""

from dataclasses import dataclass, field

import numpy as np

from kestrel.sim.params import VehicleParams
from kestrel.tools.metrics import step_response

G = 9.81
DT_PHYS = 0.001                 # physics step (s)
DT_CTRL = 0.004                 # controller step (s): 250 Hz, like the altitude loop of the FC
DURATION = 20.0
STEPS = ((1.0, 1.0), (6.0, 2.0), (11.0, 1.0))      # (time, target altitude)
PAYLOAD_T, PAYLOAD_KG = 14.0, 0.3
ALT_NOISE, VEL_NOISE = 0.03, 0.05                  # 1-sigma with --noise (m, m/s)


def target_at(t: float) -> float:
    z = 0.0
    for t0, z0 in STEPS:
        if t >= t0:
            z = z0
    return z


@dataclass
class AltitudeWorld:
    """The true vertical motion of the vehicle."""

    vehicle: VehicleParams = field(default_factory=VehicleParams)
    z: float = 0.0              # altitude (m)
    vz: float = 0.0             # vertical velocity (m/s)
    thrust: float = 0.0         # actual total thrust (N), lags the command
    extra_mass: float = 0.0     # payload (kg)

    @property
    def max_thrust(self) -> float:
        return 4 * self.vehicle.f_max

    def step(self, dt: float, thrust_cmd: float) -> None:
        v = self.vehicle
        cmd = min(max(thrust_cmd, 0.0), self.max_thrust)
        self.thrust += (cmd - self.thrust) * dt / v.tau_motor
        m = v.mass + self.extra_mass
        az = self.thrust / m - G - v.drag * self.vz
        self.vz += az * dt
        self.z += self.vz * dt
        if self.z <= 0.0:                          # on the ground
            self.z = 0.0
            self.vz = max(self.vz, 0.0)


def run(controller, noise: bool = False, seed: int = 1) -> dict:
    """Fly the scenario with ``controller.update(dt, target, alt, vel) -> thrust (N)``."""
    world = AltitudeWorld()
    rng = np.random.default_rng(seed)
    n_ctrl = round(DT_CTRL / DT_PHYS)
    n = round(DURATION / DT_PHYS)
    log = {k: [] for k in ("t", "z", "vz", "target", "thrust_cmd", "thrust")}
    cmd = 0.0
    for i in range(n):
        t = i * DT_PHYS
        if t >= PAYLOAD_T:
            world.extra_mass = PAYLOAD_KG
        target = target_at(t)
        if i % n_ctrl == 0:
            alt, vel = world.z, world.vz
            if noise:
                alt += rng.normal(0, ALT_NOISE)
                vel += rng.normal(0, VEL_NOISE)
            cmd = float(controller.update(DT_CTRL, target, alt, vel))
            if not np.isfinite(cmd):
                raise ValueError(f"update() returned {cmd} at t = {t:.3f} s")
        world.step(DT_PHYS, cmd)
        if i % 10 == 0:                           # log at 100 Hz
            for k, val in (("t", t), ("z", world.z), ("vz", world.vz), ("target", target),
                           ("thrust_cmd", cmd), ("thrust", world.thrust)):
                log[k].append(val)
    return {k: np.array(v) for k, v in log.items()}


# --- grading

@dataclass
class Check:
    name: str
    passed: bool
    value: str
    hint: str


def grade(log: dict) -> list[Check]:
    t, z = log["t"], log["z"]
    checks = []
    starts = [0.0] + [z0 for _, z0 in STEPS[:-1]]
    ends = [t0 for t0, _ in STEPS[1:]] + [PAYLOAD_T]
    for (t0, z1), z0, t1 in zip(STEPS, starts, ends, strict=True):
        name = f"{z0:g} m -> {z1:g} m"
        z_start = z[np.searchsorted(t, t0)]
        if abs(z_start - z0) > 0.2 * abs(z1 - z0):      # never reached the previous target
            for what in ("gets there", "overshoot < 10 %", "settles"):
                checks.append(Check(f"{name}: {what}", False, f"started at {z_start:.2f} m",
                                    "Fix the previous step first."))
            continue
        rise, over, settle, _ = step_response(t, z, z0, z1, t0, t1, band=0.05)
        checks.append(Check(f"{name}: gets there (rise < 2 s)", rise < 2.0,
                            f"{rise:.2f} s" if np.isfinite(rise) else "never",
                            "Not enough thrust? Below m*g the vehicle cannot even lift off."))
        arrived = bool(np.isfinite(rise))
        checks.append(Check(f"{name}: overshoot < 10 %", arrived and over < 10.0,
                            f"{over:.1f} %" if arrived else "did not get there",
                            "Too much overshoot: more damping (D) or less P."))
        checks.append(Check(f"{name}: settles within 5 cm in < 3 s",
                            np.isfinite(settle) and settle < 3.0,
                            f"{settle:.2f} s" if np.isfinite(settle) else "never",
                            "Still moving or oscillating: look at the plot."))
    before = (t >= PAYLOAD_T - 1.0) & (t < PAYLOAD_T)
    err = float(np.mean(np.abs(z[before] - log["target"][before])))
    checks.append(Check("holds 1 m without a steady error (< 2 cm)", err < 0.02,
                        f"{100 * err:.1f} cm",
                        "A steady error: something has to carry the weight when the error is 0."))
    after = t >= DURATION - 1.0
    err = float(np.mean(np.abs(z[after] - log["target"][after])))
    sag = float(log["target"][t >= PAYLOAD_T][0] - z[t >= PAYLOAD_T].min())
    checks.append(Check("back to 1 m after the payload (< 2 cm)", err < 0.02,
                        f"{100 * err:.1f} cm (dropped {100 * sag:.0f} cm)",
                        "The controller does not know the mass changed: it must learn the "
                        "missing thrust from the error that stays."))
    return checks


def format_grade(checks: list[Check]) -> str:
    lines = []
    for c in checks:
        mark = "PASS" if c.passed else "FAIL"
        lines.append(f"  [{mark}] {c.name:<45} {c.value}")
        if not c.passed:
            lines.append(f"         hint: {c.hint}")
    n = sum(c.passed for c in checks)
    lines.append(f"\n  {n} / {len(checks)} checks passed")
    return "\n".join(lines)


KNOWN_FIELDS = ("mass", "g", "max_thrust")


def describe(controller) -> str:
    """The controller's own numeric settings, e.g. "kp=20, kd=5" (call before flying)."""
    items = [f"{k}={v:g}" for k, v in vars(controller).items()
             if k not in KNOWN_FIELDS and isinstance(v, (int, float)) and not isinstance(v, bool)]
    return ", ".join(items) or "no settings"


def plot(logs: dict[str, dict], fname, labels: dict[str, str] | None = None,
         subtitle: str = "") -> None:
    """``labels`` maps a run name to its legend text (e.g. its gains and score)."""
    from matplotlib.figure import Figure

    labels = labels or {}
    fig = Figure(figsize=(10, 7), layout="constrained")
    ax1, ax2 = fig.subplots(2, 1, sharex=True)
    first = next(iter(logs.values()))
    ax1.plot(first["t"], first["target"], "k--", lw=1, label="target")
    for name, log in logs.items():
        label = labels.get(name, name)
        ax1.plot(log["t"], log["z"], label=label)
        ax2.plot(log["t"], log["thrust_cmd"], lw=0.8, label=f"thrust command ({name})")
    v = VehicleParams()
    ax2.axhline(v.mass * G, color="grey", lw=0.8, ls=":", label="hover thrust (no payload)")
    ax2.axhline((v.mass + PAYLOAD_KG) * G, color="grey", lw=0.8, ls="-.",
                label="hover thrust (with payload)")
    for ax in (ax1, ax2):
        ax.axvline(PAYLOAD_T, color="tab:red", lw=0.8, alpha=0.6)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper left", fontsize=8)
    ax1.set_ylabel("altitude (m)")
    fig.suptitle("Lab 1: altitude only  (red line = 0.3 kg payload hooked on)"
                 + (f"\n{subtitle}" if subtitle else ""), fontsize=11)
    ax2.set_ylabel("thrust (N)")
    ax2.set_ylim(-1, 4 * v.f_max + 1)
    ax2.set_xlabel("time (s)")
    fig.savefig(fname, dpi=110)
