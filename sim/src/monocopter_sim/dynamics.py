"""Nonlinear 6-DOF dynamics of the ducted monocopter.

Conventions (shared with the firmware):
- World frame: z up. Body frame: z along the motor axis, out of the top.
- State x (13): [x, y, z, vx, vy, vz, roll, pitch, yaw, p, q, r, omega]
  position/velocity in the world frame, ZYX Euler angles, body rates, and the
  combined motor speed.
- Input u (5): [a1, a2, a3, a4, omega_cmd] - vane angles (rad), motor command.
- Vane i sits at angle (i-1)*90 deg about body z (counter-clockwise seen from
  above, vane 1 on body +x). Positive deflection pushes the exhaust so the
  force on the body points counter-clockwise (tangential).

Simplifications in v0: vane drag, ground effect, battery sag and aerodynamic
drag on the body are neglected; the coaxial motors' torques and gyroscopic
effects are assumed to cancel.
"""

from __future__ import annotations

import numpy as np

from .params import VehicleParams

X, Y, Z, VX, VY, VZ, ROLL, PITCH, YAW, P, Q, R, OMEGA = range(13)
N_STATE = 13
N_INPUT = 5
OMEGA_CMD = 4

_VANE_ANGLES = np.deg2rad([0.0, 90.0, 180.0, 270.0])


def rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Body-to-world rotation for ZYX (yaw-pitch-roll) Euler angles."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def vane_wrench(
    thrust_n: float, vanes_rad: np.ndarray, p: VehicleParams
) -> tuple[np.ndarray, np.ndarray]:
    """Body-frame force and torque (about the COM) produced by the four vanes."""
    lift = p.vane_lift_per_rad(thrust_n) * np.asarray(vanes_rad, dtype=float)
    r, l = p.vane_radius_from_axis_m, p.vane_arm_below_com_m
    c, s = np.cos(_VANE_ANGLES), np.sin(_VANE_ANGLES)
    positions = np.stack([r * c, r * s, np.full(4, -l)], axis=1)
    directions = np.stack([-s, c, np.zeros(4)], axis=1)
    forces = lift[:, None] * directions
    return forces.sum(axis=0), np.cross(positions, forces).sum(axis=0)


def state_derivative(
    x: np.ndarray, u: np.ndarray, p: VehicleParams, motor_lag: bool = True
) -> np.ndarray:
    """dx/dt for state x and input u. With motor_lag=False the motor follows
    its command instantly (the controller design model)."""
    roll, pitch, yaw = x[ROLL], x[PITCH], x[YAW]
    rates = x[P : R + 1]
    omega = x[OMEGA] if motor_lag else u[OMEGA_CMD]
    thrust = p.thrust_coeff * omega**2

    force_b, torque_b = vane_wrench(thrust, u[:4], p)
    force_b = force_b + np.array([0.0, 0.0, thrust])

    accel = rotation_matrix(roll, pitch, yaw) @ force_b / p.mass_kg
    accel[2] -= p.gravity_m_s2

    cr, sr = np.cos(roll), np.sin(roll)
    cp, tp = np.cos(pitch), np.tan(pitch)
    euler_rates = np.array(
        [
            [1.0, sr * tp, cr * tp],
            [0.0, cr, -sr],
            [0.0, sr / cp, cr / cp],
        ]
    ) @ rates

    J = p.inertia_kg_m2
    rate_dot = (torque_b - np.cross(rates, J * rates)) / J

    omega_dot = (u[OMEGA_CMD] - x[OMEGA]) / p.motor_time_constant_s if motor_lag else 0.0

    dx = np.empty(N_STATE)
    dx[X : Z + 1] = x[VX : VZ + 1]
    dx[VX : VZ + 1] = accel
    dx[ROLL : YAW + 1] = euler_rates
    dx[P : R + 1] = rate_dot
    dx[OMEGA] = omega_dot
    return dx


def hover_trim(p: VehicleParams) -> tuple[np.ndarray, np.ndarray]:
    """Level hover at the origin: the equilibrium the controller is built around."""
    x = np.zeros(N_STATE)
    u = np.zeros(N_INPUT)
    x[OMEGA] = u[OMEGA_CMD] = p.hover_omega_rad_s
    return x, u
