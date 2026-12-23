import math

import numpy as np
import pytest

from monocopter_sim.dynamics import (
    OMEGA,
    OMEGA_CMD,
    PITCH,
    ROLL,
    VX,
    VZ,
    P,
    hover_trim,
    state_derivative,
    vane_wrench,
)
from monocopter_sim.params import load_vehicle_params

G = 9.81


@pytest.fixture
def p(params_dir):
    return load_vehicle_params(params_dir / "vehicle.yaml")


def _level(p, omega):
    x, u = hover_trim(p)
    x[OMEGA] = omega
    u[OMEGA_CMD] = omega
    return x, u


def test_hover_trim_is_equilibrium(p):
    np.testing.assert_allclose(state_derivative(*hover_trim(p), p), 0, atol=1e-9)


def test_free_fall(p):
    x, u = _level(p, 0.0)
    assert state_derivative(x, u, p)[VZ] == pytest.approx(-G)


def test_double_thrust_climbs(p):
    x, u = _level(p, p.hover_omega_rad_s * math.sqrt(2))
    assert state_derivative(x, u, p)[VZ] == pytest.approx(G)


def test_pitch_moves_forward(p):
    x, u = hover_trim(p)
    x[PITCH] = 0.1
    dx = state_derivative(x, u, p)
    assert dx[VX] == pytest.approx(G * math.sin(0.1))
    assert dx[VZ] == pytest.approx(G * (math.cos(0.1) - 1))


def _lift(p):
    return p.vane_lift_per_rad(p.weight_n) * 0.1


def test_all_vanes_yaw(p):
    force, torque = vane_wrench(p.weight_n, np.array([0.1] * 4), p)
    np.testing.assert_allclose(torque, [0, 0, 4 * p.vane_radius_from_axis_m * _lift(p)], atol=1e-12)
    np.testing.assert_allclose(force, 0, atol=1e-12)


def test_roll_pair(p):
    _, torque = vane_wrench(p.weight_n, np.array([0.1, 0, -0.1, 0]), p)
    np.testing.assert_allclose(torque, [2 * p.vane_arm_below_com_m * _lift(p), 0, 0], atol=1e-12)


def test_pitch_pair(p):
    _, torque = vane_wrench(p.weight_n, np.array([0, 0.1, 0, -0.1]), p)
    np.testing.assert_allclose(torque, [0, 2 * p.vane_arm_below_com_m * _lift(p), 0], atol=1e-12)


def test_motor_lag(p):
    x, u = hover_trim(p)
    x[OMEGA] = 0.0
    hover = p.hover_omega_rad_s
    assert state_derivative(x, u, p)[OMEGA] == pytest.approx(hover / 0.035)
    dx = state_derivative(x, u, p, motor_lag=False)
    assert dx[OMEGA] == 0
    assert dx[VZ] == pytest.approx(0, abs=1e-9)


def test_euler_kinematics(p):
    x, u = hover_trim(p)
    x[P] = 1.0
    assert state_derivative(x, u, p)[ROLL] == pytest.approx(1.0)
