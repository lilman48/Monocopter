"""Closed-loop simulation: nonlinear plant (RK4) + the cascaded controller."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Callable

import numpy as np

from . import dynamics as dyn
from .controller import CascadedController, Setpoint
from .lqr import Gains
from .params import ControllerConfig, VehicleParams

DIVERGENCE_TILT_RAD = 1.2

_NOISE_INDICES = {
    "angle": [dyn.ROLL, dyn.PITCH, dyn.YAW],
    "rate": [dyn.P, dyn.Q, dyn.R],
    "z": [dyn.Z],
    "xy": [dyn.X, dyn.Y],
    "vel": [dyn.VX, dyn.VY, dyn.VZ],
}


@dataclass
class SimResult:
    t: np.ndarray  # (N,) seconds, one sample per control step
    x: np.ndarray  # (N, 13) true state
    u: np.ndarray  # (N, 5) command applied to the plant
    setpoints: list[Setpoint]
    diverged: bool


def _rk4(x: np.ndarray, u: np.ndarray, p: VehicleParams, h: float) -> np.ndarray:
    f = dyn.state_derivative
    k1 = f(x, u, p)
    k2 = f(x + h / 2 * k1, u, p)
    k3 = f(x + h / 2 * k2, u, p)
    k4 = f(x + h * k3, u, p)
    return x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def _is_diverged(x: np.ndarray) -> bool:
    return (
        not np.isfinite(x).all()
        or abs(x[dyn.ROLL]) > DIVERGENCE_TILT_RAD
        or abs(x[dyn.PITCH]) > DIVERGENCE_TILT_RAD
    )


def simulate(
    p: VehicleParams,
    cfg: ControllerConfig,
    gains: Gains,
    x0: np.ndarray,
    t_end: float,
    setpoint_fn: Callable[[float], Setpoint],
    noise_std: dict[str, float] | None = None,
    seed: int = 0,
    plant_dt: float = 0.001,
    control_delay_s: float = 0.0,
) -> SimResult:
    """Fly the vehicle from x0 for t_end seconds.

    The controller runs every 1/rate_hz seconds (zero-order hold); each command
    reaches the plant control_delay_s later. Stops early, with diverged=True,
    if the vehicle tips past 1.2 rad or the state stops being finite.
    """
    rng = np.random.default_rng(seed)
    ctrl = CascadedController(p, gains, cfg)
    ctrl_dt = 1.0 / cfg.rate_hz
    substeps = max(1, round(ctrl_dt / plant_dt))
    h = ctrl_dt / substeps
    n_ctrl = int(round(t_end / ctrl_dt))

    x = np.array(x0, dtype=float)
    u_applied = gains.u_trim.copy()
    pending: deque[tuple[float, np.ndarray]] = deque()
    ts, xs, us, sps = [], [], [], []
    diverged = _is_diverged(x)

    for k in range(n_ctrl + 1):
        t = k * ctrl_dt
        sp = setpoint_fn(t)
        if diverged:
            if not ts:  # started beyond the limit: keep the initial state
                ts.append(t)
                xs.append(x.copy())
                us.append(u_applied.copy())
                sps.append(sp)
            break

        measured = x.copy()
        if noise_std:
            for key, std in noise_std.items():
                idx = _NOISE_INDICES[key]
                measured[idx] += rng.normal(0.0, std, len(idx))
        pending.append((t + control_delay_s, ctrl.step(measured, sp, ctrl_dt)))

        ts.append(t)
        xs.append(x.copy())
        sps.append(sp)
        if k == n_ctrl:
            us.append(u_applied.copy())
            break

        for i in range(substeps):
            t_sub = t + i * h
            while pending and pending[0][0] <= t_sub + 1e-12:
                u_applied = pending.popleft()[1]
            if i == 0:
                us.append(u_applied.copy())
            x_next = _rk4(x, u_applied, p, h)
            if _is_diverged(x_next):
                diverged = True
                break
            x = x_next

    return SimResult(
        t=np.array(ts),
        x=np.array(xs).reshape(-1, dyn.N_STATE),
        u=np.array(us).reshape(-1, dyn.N_INPUT),
        setpoints=sps,
        diverged=bool(diverged),
    )
