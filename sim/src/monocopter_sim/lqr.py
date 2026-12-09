"""Linearization and LQR design of the two controller loops.

Inner (hover) loop, 9 states -> 5 outputs:
    [roll, pitch, yaw, p, q, r, z, vz, z_int] -> [a1, a2, a3, a4, omega_cmd]
Outer (position) loop, 6 states -> 2 outputs, in the yaw-aligned frame:
    [ex, ey, evx, evy, ex_int, ey_int] -> [roll_sp, pitch_sp]
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import numpy as np
from scipy.linalg import solve_continuous_are

from . import dynamics as dyn
from .params import ControllerConfig, VehicleParams

_HOVER_STATES = [dyn.ROLL, dyn.PITCH, dyn.YAW, dyn.P, dyn.Q, dyn.R, dyn.Z, dyn.VZ]


def lqr(A: np.ndarray, B: np.ndarray, Q: np.ndarray, R: np.ndarray) -> np.ndarray:
    """Continuous-time LQR gain K for u = -K x."""
    P = solve_continuous_are(A, B, Q, R)
    return np.linalg.solve(R, B.T @ P)


def linearize(
    f: Callable[[np.ndarray, np.ndarray], np.ndarray],
    x0: np.ndarray,
    u0: np.ndarray,
    eps: float = 1e-6,
) -> tuple[np.ndarray, np.ndarray]:
    """Central-difference Jacobians A = df/dx, B = df/du at (x0, u0)."""
    n, m = len(x0), len(u0)
    A = np.zeros((n, n))
    B = np.zeros((n, m))
    for i in range(n):
        d = np.zeros(n)
        d[i] = eps
        A[:, i] = (f(x0 + d, u0) - f(x0 - d, u0)) / (2 * eps)
    for j in range(m):
        d = np.zeros(m)
        d[j] = eps
        B[:, j] = (f(x0, u0 + d) - f(x0, u0 - d)) / (2 * eps)
    return A, B


def hover_design_model(p: VehicleParams) -> tuple[np.ndarray, np.ndarray]:
    """Linear hover model (motor lag neglected) augmented with z_int' = z."""
    x0, u0 = dyn.hover_trim(p)
    A_full, B_full = linearize(
        lambda x, u: dyn.state_derivative(x, u, p, motor_lag=False), x0, u0
    )
    idx = np.array(_HOVER_STATES)
    A = np.zeros((9, 9))
    B = np.zeros((9, 5))
    A[:8, :8] = A_full[np.ix_(idx, idx)]
    B[:8, :] = B_full[idx, :]
    A[8, 6] = 1.0  # z_int integrates z
    return A, B


def position_design_model(p: VehicleParams) -> tuple[np.ndarray, np.ndarray]:
    """Small-angle translation model: x'' = g*pitch, y'' = -g*roll, + integrators."""
    g = p.gravity_m_s2
    A = np.zeros((6, 6))
    A[0, 2] = A[1, 3] = 1.0  # position <- velocity
    A[4, 0] = A[5, 1] = 1.0  # integrators <- position
    B = np.zeros((6, 2))
    B[2, 1] = g  # vx' = g * pitch
    B[3, 0] = -g  # vy' = -g * roll
    return A, B


@dataclass(frozen=True)
class Gains:
    k_hover: np.ndarray  # (5, 9)
    k_pos: np.ndarray  # (2, 6)
    u_trim: np.ndarray  # (5,)


def _bryson(max_values: np.ndarray) -> np.ndarray:
    return np.diag(1.0 / np.asarray(max_values, dtype=float) ** 2)


def design_gains(p: VehicleParams, cfg: ControllerConfig) -> Gains:
    A_h, B_h = hover_design_model(p)
    k_hover = lqr(A_h, B_h, _bryson(cfg.hover_max_state), _bryson(cfg.hover_max_input))
    A_p, B_p = position_design_model(p)
    k_pos = lqr(A_p, B_p, _bryson(cfg.pos_max_state), _bryson(cfg.pos_max_input))
    _, u_trim = dyn.hover_trim(p)
    return Gains(k_hover=k_hover, k_pos=k_pos, u_trim=u_trim)
