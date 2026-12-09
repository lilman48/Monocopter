"""Figures of simulation runs."""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from . import dynamics as dyn  # noqa: E402
from .simulate import SimResult  # noqa: E402


MIN_HALF_SPAN_DEG = 1.0  # keeps numerical noise (1e-12 deg) from filling a panel


def _min_span(ax, half_span: float) -> None:
    lo, hi = ax.get_ylim()
    mid = (lo + hi) / 2
    if hi - lo < 2 * half_span:
        ax.set_ylim(mid - half_span, mid + half_span)


def plot_result(result: SimResult, title: str, path: Path) -> None:
    t, x, u = result.t, result.x, result.u
    sp = result.setpoints
    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    fig.suptitle(title, fontsize=14)

    ax = axes[0]
    for idx, name, color in ((dyn.X, "x", "C0"), (dyn.Y, "y", "C1"), (dyn.Z, "z", "C2")):
        ax.plot(t, x[:, idx], color=color, label=name)
        ax.plot(t, [getattr(s, name) for s in sp], color=color, ls="--", lw=1, alpha=0.7)
    ax.set_ylabel("Position [m]")
    ax.legend(loc="upper right", ncol=3, title="dashed = setpoint", title_fontsize=8)

    ax = axes[1]
    for idx, name in ((dyn.ROLL, "roll"), (dyn.PITCH, "pitch"), (dyn.YAW, "yaw")):
        ax.plot(t, np.degrees(x[:, idx]), label=name)
    ax.set_ylabel("Attitude [deg]")
    _min_span(ax, MIN_HALF_SPAN_DEG)
    ax.legend(loc="upper right", ncol=3)

    ax = axes[2]
    for i in range(4):
        ax.plot(t, np.degrees(u[:, i]), lw=1, label=f"vane {i + 1}")
    ax.set_ylabel("Vane angle [deg]")
    _min_span(ax, MIN_HALF_SPAN_DEG)
    ax.set_xlabel("Time [s]")
    ax.legend(loc="upper left", ncol=4, fontsize=8)
    ax2 = ax.twinx()
    ax2.plot(t, u[:, dyn.OMEGA_CMD] * 60 / (2 * np.pi) / 1000, color="k", lw=1.5, label="motor")
    ax2.set_ylabel("Motor speed [krpm]")
    ax2.legend(loc="upper right", fontsize=8)

    for a in axes:
        a.grid(alpha=0.3)
    fig.tight_layout()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=120)
    plt.close(fig)
