import math

import numpy as np
import pytest

from monocopter_sim.controller import CascadedController, Setpoint
from monocopter_sim.dynamics import OMEGA_CMD, ROLL, X, YAW, Z, hover_trim
from monocopter_sim.lqr import design_gains
from monocopter_sim.params import load_controller_config, load_vehicle_params

DT = 0.005


@pytest.fixture
def setup(params_dir):
    p = load_vehicle_params(params_dir / "vehicle.yaml")
    cfg = load_controller_config(params_dir / "controller.yaml")
    return p, cfg, design_gains(p, cfg)


def _controller(setup):
    p, cfg, gains = setup
    return CascadedController(p, gains, cfg)


def test_at_setpoint_outputs_trim(setup):
    p, _, gains = setup
    x, _ = hover_trim(p)
    u = _controller(setup).step(x, Setpoint(), DT)
    np.testing.assert_allclose(u, gains.u_trim, atol=1e-9)


def test_yaw_wrap(setup):
    p, _, _ = setup
    x, _ = hover_trim(p)
    x[YAW] = 3.1
    u_wrapped = _controller(setup).step(x, Setpoint(yaw=-3.1), DT)
    x[YAW] = 6.2 - 2 * math.pi
    u_direct = _controller(setup).step(x, Setpoint(), DT)
    np.testing.assert_allclose(u_wrapped, u_direct, atol=1e-9)


def test_yaw_frame(setup):
    p, _, _ = setup
    x, _ = hover_trim(p)
    x[YAW] = math.pi / 2
    x[X] = -1.0
    ctrl = _controller(setup)
    ctrl.step(x, Setpoint(), DT)
    roll_sp, pitch_sp = ctrl.attitude_setpoint
    # Facing +y (yaw 90 deg) and short of the setpoint in world x, the vehicle
    # must move toward its own left (body -y), which needs positive roll.
    assert roll_sp > 0.01
    assert abs(pitch_sp) < 1e-9


def test_integrator_clamped(setup):
    p, _, _ = setup
    x, _ = hover_trim(p)
    x[X] = -5.0
    ctrl = _controller(setup)
    for _ in range(20_000):
        ctrl.step(x, Setpoint(z=1.0), DT)
    assert abs(ctrl.z_int) <= 0.5
    assert np.all(np.abs(ctrl.xy_int) <= 0.6)


def test_outputs_clamped(setup):
    p, _, _ = setup
    x, _ = hover_trim(p)
    x[ROLL] = 1.0
    x[Z] = -3.0
    u = _controller(setup).step(x, Setpoint(), DT)
    assert np.all(np.abs(u[:4]) <= 0.1745 + 1e-12)
    assert 0 <= u[OMEGA_CMD] <= 3665


def test_motor_floor_when_far_above_setpoint(setup):
    p, _, _ = setup
    x, _ = hover_trim(p)
    x[Z] = 2.0  # 2 m above the setpoint
    u = _controller(setup).step(x, Setpoint(), DT)
    assert u[OMEGA_CMD] >= 0.6 * p.hover_omega_rad_s - 1e-9
