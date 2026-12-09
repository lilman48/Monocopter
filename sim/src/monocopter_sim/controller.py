"""The cascaded flight controller. The firmware runs this same logic in C++.

Each step: position loop -> roll/pitch setpoints -> hover loop -> actuators.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from . import dynamics as dyn
from .lqr import Gains
from .params import ControllerConfig, VehicleParams


@dataclass
class Setpoint:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0


def wrap_angle(a: float) -> float:
    """Wrap to [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


class CascadedController:
    def __init__(self, p: VehicleParams, gains: Gains, cfg: ControllerConfig):
        self.p = p
        self.gains = gains
        self.cfg = cfg
        # Floor on motor speed in flight: vane lift scales with thrust, so
        # dropping the motor would also drop all attitude control.
        self.omega_min = cfg.omega_min_frac_hover * p.hover_omega_rad_s
        self.reset()

    def reset(self) -> None:
        self.z_int = 0.0
        self.xy_int = np.zeros(2)
        self.attitude_setpoint = (0.0, 0.0)

    def step(self, x_meas: np.ndarray, sp: Setpoint, dt: float) -> np.ndarray:
        cfg, g = self.cfg, self.gains
        yaw = x_meas[dyn.YAW]

        # Position loop, in the yaw-aligned frame.
        c, s = math.cos(yaw), math.sin(yaw)
        to_yaw_frame = np.array([[c, s], [-s, c]])
        e_pos = to_yaw_frame @ np.array([x_meas[dyn.X] - sp.x, x_meas[dyn.Y] - sp.y])
        e_vel = to_yaw_frame @ x_meas[dyn.VX : dyn.VY + 1]
        self.xy_int = np.clip(
            self.xy_int + e_pos * dt, -cfg.xy_int_limit, cfg.xy_int_limit
        )
        tilt_sp = -g.k_pos @ np.concatenate([e_pos, e_vel, self.xy_int])
        roll_sp, pitch_sp = np.clip(tilt_sp, -cfg.tilt_max_rad, cfg.tilt_max_rad)
        self.attitude_setpoint = (float(roll_sp), float(pitch_sp))

        # Hover loop: attitude + altitude.
        e_z = float(np.clip(x_meas[dyn.Z] - sp.z, -cfg.z_err_max_m, cfg.z_err_max_m))
        self.z_int = float(np.clip(self.z_int + e_z * dt, -cfg.z_int_limit, cfg.z_int_limit))
        e_hover = np.array(
            [
                x_meas[dyn.ROLL] - roll_sp,
                x_meas[dyn.PITCH] - pitch_sp,
                wrap_angle(yaw - sp.yaw),
                x_meas[dyn.P],
                x_meas[dyn.Q],
                x_meas[dyn.R],
                e_z,
                x_meas[dyn.VZ],
                self.z_int,
            ]
        )
        u = g.u_trim - g.k_hover @ e_hover
        vmax = self.p.vane_max_angle_rad
        u[:4] = np.clip(u[:4], -vmax, vmax)
        u[dyn.OMEGA_CMD] = np.clip(u[dyn.OMEGA_CMD], self.omega_min, self.p.omega_max_rad_s)
        return u
