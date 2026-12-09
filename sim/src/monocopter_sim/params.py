"""Load and validate the parameter files in ``params/``.

Every error names the offending key with its full dotted path, so a typo in a
YAML file points straight at the line to fix.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml


def _get(data: dict, dotted: str) -> Any:
    node: Any = data
    for part in dotted.split("."):
        if not isinstance(node, dict) or part not in node:
            raise ValueError(f"missing required key '{dotted}'")
        node = node[part]
    return node


def _positive(data: dict, dotted: str) -> float:
    value = _get(data, dotted)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"'{dotted}' must be a number, got {value!r}")
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"'{dotted}' must be a positive number, got {value!r}")
    return float(value)


def _load_yaml(path: Path) -> dict:
    data = yaml.safe_load(Path(path).read_text())
    if not isinstance(data, dict):
        raise ValueError(f"{path} does not contain a YAML mapping")
    return data


@dataclass(frozen=True)
class VehicleParams:
    mass_kg: float
    inertia_kg_m2: np.ndarray  # [xx, yy, zz] about the center of mass
    thrust_coeff: float  # N / (rad/s)^2, both motors combined
    motor_time_constant_s: float
    omega_max_rad_s: float
    duct_inner_diameter_m: float
    vane_area_m2: float
    vane_lift_slope_per_rad: float
    vane_arm_below_com_m: float
    vane_radius_from_axis_m: float
    vane_max_angle_rad: float
    gravity_m_s2: float
    air_density_kg_m3: float

    @property
    def weight_n(self) -> float:
        return self.mass_kg * self.gravity_m_s2

    @property
    def duct_area_m2(self) -> float:
        return math.pi * self.duct_inner_diameter_m**2 / 4

    @property
    def hover_omega_rad_s(self) -> float:
        return math.sqrt(self.weight_n / self.thrust_coeff)

    def vane_lift_per_rad(self, thrust_n: float) -> float:
        """Lift of one vane per radian of deflection at the given total thrust.

        Momentum theory gives exhaust speed^2 = T / (rho * A_duct), so
        L = 0.5 * rho * v^2 * S * CL_alpha * a = T * S * CL_alpha / (2 A_duct) * a.
        """
        return thrust_n * self.vane_area_m2 * self.vane_lift_slope_per_rad / (
            2 * self.duct_area_m2
        )


def load_vehicle_params(path: Path) -> VehicleParams:
    d = _load_yaml(path)
    mass = _positive(d, "mass_kg")
    if not 0.1 <= mass <= 5.0:
        raise ValueError(
            f"'mass_kg' is {mass}, outside 0.1-5: it must be in kilograms "
            "(e.g. 0.97, not 970)"
        )
    return VehicleParams(
        mass_kg=mass,
        inertia_kg_m2=np.array(
            [_positive(d, f"inertia_kg_m2.{k}") for k in ("xx", "yy", "zz")]
        ),
        thrust_coeff=_positive(d, "motor.thrust_coeff_n_per_rad_s2"),
        motor_time_constant_s=_positive(d, "motor.time_constant_s"),
        omega_max_rad_s=_positive(d, "motor.omega_max_rad_s"),
        duct_inner_diameter_m=_positive(d, "duct.inner_diameter_m"),
        vane_area_m2=_positive(d, "vanes.area_m2"),
        vane_lift_slope_per_rad=_positive(d, "vanes.lift_slope_per_rad"),
        vane_arm_below_com_m=_positive(d, "vanes.arm_below_com_m"),
        vane_radius_from_axis_m=_positive(d, "vanes.radius_from_axis_m"),
        vane_max_angle_rad=_positive(d, "vanes.max_angle_rad"),
        gravity_m_s2=_positive(d, "environment.gravity_m_s2"),
        air_density_kg_m3=_positive(d, "environment.air_density_kg_m3"),
    )


HOVER_STATE_KEYS = ("roll", "pitch", "yaw", "p", "q", "r", "z", "vz", "z_int")
POS_STATE_KEYS = ("x", "y", "vx", "vy", "x_int", "y_int")


@dataclass(frozen=True)
class ControllerConfig:
    rate_hz: float
    hover_max_state: np.ndarray  # (9,) Bryson max deviations, HOVER_STATE_KEYS order
    hover_max_input: np.ndarray  # (5,) [vane x4, omega]
    pos_max_state: np.ndarray  # (6,) POS_STATE_KEYS order
    pos_max_input: np.ndarray  # (2,) [roll_sp, pitch_sp]
    tilt_max_rad: float
    z_int_limit: float
    xy_int_limit: float


def load_controller_config(path: Path) -> ControllerConfig:
    d = _load_yaml(path)
    vane = _positive(d, "hover.max_input.vane")
    tilt = _positive(d, "position.max_input.tilt")
    return ControllerConfig(
        rate_hz=_positive(d, "rate_hz"),
        hover_max_state=np.array(
            [_positive(d, f"hover.max_state.{k}") for k in HOVER_STATE_KEYS]
        ),
        hover_max_input=np.array([vane] * 4 + [_positive(d, "hover.max_input.omega")]),
        pos_max_state=np.array(
            [_positive(d, f"position.max_state.{k}") for k in POS_STATE_KEYS]
        ),
        pos_max_input=np.array([tilt, tilt]),
        tilt_max_rad=_positive(d, "limits.tilt_max_rad"),
        z_int_limit=_positive(d, "limits.z_int_limit"),
        xy_int_limit=_positive(d, "limits.xy_int_limit"),
    )
