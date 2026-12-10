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
