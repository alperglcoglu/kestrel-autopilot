"""Matplotlib overview plot of a run."""

import numpy as np
from matplotlib.figure import Figure


def plot_overview(log, fname, title="Quadrotor: altitude + attitude + rate control",
                  markers=(), changes=()):
    """Position, attitude, body rates and motor forces vs time.

    markers: disturbance times (red bands). changes: [(t, label)] in-flight parameter
    changes (green dashed lines, labelled on the top axis).
    """
    t, deg = log["t"], np.degrees
    fig = Figure(figsize=(10, 11))
    ax = fig.subplots(4, 1, sharex=True)

    pos_mode = not np.all(np.isnan(log["pos_sp"][:, 0]))
    for i, (name, c) in enumerate((("x", "C1"), ("y", "C2"), ("z", "C0"))):
        label = name if pos_mode or name == "z" else f"{name} (drift)"
        ax[0].plot(t, log["pos"][:, i], c, label=label)
        ax[0].plot(t, log["pos_sp"][:, i], c + "--", alpha=0.6)
    ax[0].set_ylabel("Position (m)  [dashed = setpoint]")
    ax[0].legend(loc="upper left")

    names = ["roll", "pitch", "yaw"]
    for i, c in enumerate(["C0", "C1", "C2"]):
        ax[1].plot(t, deg(log["eul"][:, i]), c, label=names[i])
        ax[1].plot(t, deg(log["eul_sp"][:, i]), c + "--", alpha=0.6)
    ax[1].set_ylabel("Angle (°)  [dashed = setpoint]")
    ax[1].legend(loc="upper left")

    for i, c in enumerate(["C0", "C1", "C2"]):
        ax[2].plot(t, deg(log["w"][:, i]), c, label=names[i] + " rate")
        ax[2].plot(t, deg(log["w_sp"][:, i]), c + "--", alpha=0.6)
    ax[2].set_ylabel("Body rate (°/s)")
    ax[2].legend(loc="upper left")

    for i in range(4):
        ax[3].plot(t, log["f"][:, i], label=f"M{i + 1}")
    ax[3].set_ylabel("Motor force (N)")
    ax[3].set_xlabel("Time (s)")
    ax[3].legend(loc="upper left", ncol=4)

    for a in ax:
        a.grid(alpha=0.3)
        for tm in markers:
            a.axvline(tm, color="r", alpha=0.25, lw=4)
        for tm, _ in changes:
            a.axvline(tm, color="g", ls="--", lw=1.2)
    for tm, label in changes:
        ax[0].annotate(label, (tm, 1.0), xycoords=("data", "axes fraction"),
                       xytext=(3, -12), textcoords="offset points", color="g", fontsize=8)
    fig.suptitle(title + ("  (red band = disturbance)" if markers else ""))
    fig.tight_layout()
    fig.savefig(fname, dpi=120)
    return fname


def plot_route(log, fname, title="Route (top view)"):
    """Top view of a mission: waypoints, acceptance circles, setpoint and flown path."""
    fig = Figure(figsize=(7, 7))
    ax = fig.subplots()
    wps, r = log["waypoints"], float(log["acceptance_radius"])
    active = log["wp_idx"] >= 0
    start = log["pos"][active][0] if active.any() else np.zeros(3)
    route = np.vstack([start, wps])
    ax.plot(route[:, 0], route[:, 1], color="0.5", ls=":", lw=1, label="route")
    ax.plot(log["pos_sp"][active, 0], log["pos_sp"][active, 1], "C1--", lw=1,
            label="setpoint (carrot)")
    ax.plot(log["pos"][:, 0], log["pos"][:, 1], "C0", lw=1.5, label="vehicle")
    for i, (x, y, _) in enumerate(wps):
        ax.add_patch(matplotlib_circle((x, y), r))
        ax.annotate(f"WP{i + 1}", (x, y), xytext=(6, 6), textcoords="offset points")
    ax.plot(wps[:, 0], wps[:, 1], "ko", ms=4)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(alpha=0.3)
    ax.legend(loc="center", fontsize=9)
    ax.set_title(title)
    fig.tight_layout()
    fig.savefig(fname, dpi=120)
    return fname


def matplotlib_circle(center, radius):
    from matplotlib.patches import Circle
    return Circle(center, radius, fill=False, ls="--", color="0.4", lw=0.8)


def plot_sensors(log, fname, title="Sensors vs truth"):
    """What the FC was given (coloured) against the true value (black), per sensor."""
    t, deg = log["t"], np.degrees
    fig = Figure(figsize=(10, 12))
    ax = fig.subplots(5, 1, sharex=True)

    ax[0].plot(t, deg(log["w"][:, 0]), "k", lw=1, label="true roll rate")
    ax[0].plot(t, deg(log["gyro"][:, 0]), "C0", lw=0.6, alpha=0.85, label="gyro x (measured)")
    ax[0].set_ylabel("Roll rate (°/s)")

    ax[1].plot(t, log["accel_true"][:, 2], "k", lw=1, label="true specific force z")
    ax[1].plot(t, log["accel"][:, 2], "C1", lw=0.6, alpha=0.85, label="accel z (measured)")
    ax[1].set_ylabel("Accel z (m/s²)")

    ax[2].plot(t, log["pos"][:, 2], "k", lw=1, label="true altitude")
    ax[2].plot(t, log["baro"], "C2", lw=0.8, alpha=0.85, label="baro (50 Hz)")
    ax[2].set_ylabel("Altitude (m)")

    ax[3].plot(t, log["pos"][:, 1], "k", lw=1, label="true y")
    ax[3].step(t, log["gps_pos"][:, 1], "C3", lw=0.8, alpha=0.85, where="post",
               label="GPS y (10 Hz, late)")
    ax[3].set_ylabel("y (m)")

    ax[4].plot(t, log["vel"][:, 1], "k", lw=1, label="true vy")
    ax[4].step(t, log["gps_vel"][:, 1], "C4", lw=0.8, alpha=0.85, where="post", label="GPS vy")
    ax[4].set_ylabel("vy (m/s)")
    ax[4].set_xlabel("Time (s)")

    for a in ax:
        a.grid(alpha=0.3)
        a.legend(loc="upper left", ncol=2, fontsize=8)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(fname, dpi=120)
    return fname


def _att_err(log):
    from kestrel.rotations import q_to_euler
    est = np.array([q_to_euler(q) for q in log["est_q"]])
    true = np.array([q_to_euler(q) for q in log["true_q"]])
    err = np.degrees(est - true)
    err[:, 2] = (err[:, 2] + 180) % 360 - 180
    return err


def plot_estimators(logs: dict, fname, title="Estimate minus truth"):
    """Estimation errors over time, one line per estimator (logs: {name: log})."""
    fig = Figure(figsize=(10, 12))
    ax = fig.subplots(5, 1, sharex=True)
    for k, (name, log) in enumerate(logs.items()):
        t, c = log["t"], f"C{k}"
        err = _att_err(log)
        for i in range(3):
            ax[i].plot(t, err[:, i], c, lw=0.8, label=name)
        ax[3].plot(t, np.linalg.norm(log["est_pos"] - log["true_pos"], axis=1) * 100, c, lw=0.8,
                   label=name)
        if "true_gyro_bias" in log:
            e = np.degrees(np.linalg.norm(log["est_gyro_bias"] - log["true_gyro_bias"], axis=1))
            ax[4].plot(t, e, c, lw=0.8, label=name)
    for i, n in enumerate(("Roll", "Pitch", "Yaw")):
        ax[i].set_ylabel(f"{n} error (°)")
    ax[3].set_ylabel("Position error (cm)")
    ax[4].set_ylabel("Gyro bias error (°/s)")
    ax[4].set_xlabel("Time (s)")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(loc="upper right", ncol=4, fontsize=8)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(fname, dpi=120)
    return fname
