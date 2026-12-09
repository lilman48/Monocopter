"""Quick sizing checks: does the design have enough thrust and steering authority?"""

from __future__ import annotations

from dataclasses import dataclass

from .params import VehicleParams

MIN_THRUST_TO_WEIGHT = 2.0


@dataclass
class Check:
    name: str
    value: float
    unit: str
    threshold: float | None  # minimum acceptable value; None = informational
    passed: bool | None


def thrust_to_weight(p: VehicleParams) -> float:
    return p.thrust_coeff * p.omega_max_rad_s**2 / p.weight_n


def sizing_report(p: VehicleParams) -> list[Check]:
    """Thrust margin, plus the largest angular acceleration the vanes can give
    at hover thrust and full deflection."""
    lift_max = p.vane_lift_per_rad(p.weight_n) * p.vane_max_angle_rad
    jxx, jyy, jzz = p.inertia_kg_m2
    l, r = p.vane_arm_below_com_m, p.vane_radius_from_axis_m
    tw = thrust_to_weight(p)
    return [
        Check("thrust_to_weight", tw, "-", MIN_THRUST_TO_WEIGHT, tw >= MIN_THRUST_TO_WEIGHT),
        Check("roll_accel_max", 2 * l * lift_max / jxx, "rad/s^2", None, None),
        Check("pitch_accel_max", 2 * l * lift_max / jyy, "rad/s^2", None, None),
        Check("yaw_accel_max", 4 * r * lift_max / jzz, "rad/s^2", None, None),
    ]
