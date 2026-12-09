import math

import numpy as np
import pytest

from monocopter_sim.controller import Setpoint
from monocopter_sim.dynamics import OMEGA_CMD, ROLL, X, Y, YAW, Z, hover_trim
from monocopter_sim.lqr import design_gains
from monocopter_sim.params import load_controller_config, load_vehicle_params
from monocopter_sim.simulate import simulate

NOISE = {"angle": 0.005, "rate": 0.02, "z": 0.01, "xy": 0.02, "vel": 0.05}


@pytest.fixture
def setup(params_dir):
    p = load_vehicle_params(params_dir / "vehicle.yaml")
    cfg = load_controller_config(params_dir / "controller.yaml")
    return p, cfg, design_gains(p, cfg)


def _at(result, t):
    return result.x[np.searchsorted(result.t, t - 1e-9)]


def _run(setup, x0=None, t_end=5.0, sp=None, **kw):
    p, cfg, gains = setup
    if x0 is None:
        x0, _ = hover_trim(p)
    sp = sp or Setpoint()
    return simulate(p, cfg, gains, x0, t_end, lambda t: sp, **kw)


def test_holds_hover(setup):
    r = _run(setup)
    assert not r.diverged
    assert np.max(np.abs(r.x[:, Z])) < 1e-3


def test_altitude_step(setup):
    r = _run(setup, t_end=8.0, sp=Setpoint(z=0.5))
    assert abs(_at(r, 8.0)[Z] - 0.5) < 0.02


def test_attitude_recovery(setup):
    x0, _ = hover_trim(setup[0])
    x0[ROLL] = math.radians(10)
    r = _run(setup, x0=x0)
    assert abs(_at(r, 5.0)[ROLL]) < 0.02


def test_position_step(setup):
    r = _run(setup, t_end=15.0, sp=Setpoint(x=0.5))
    assert abs(_at(r, 15.0)[X] - 0.5) < 0.05


def test_with_noise(setup):
    r1 = _run(setup, t_end=10.0, noise_std=NOISE, seed=1)
    r2 = _run(setup, t_end=10.0, noise_std=NOISE, seed=1)
    assert not r1.diverged
    assert abs(r1.x[-1, Z]) < 0.05
    np.testing.assert_array_equal(r1.x, r2.x)


def test_with_delay(setup):
    x0, _ = hover_trim(setup[0])
    x0[ROLL] = math.radians(10)
    r = _run(setup, x0=x0, control_delay_s=0.01)
    assert not r.diverged
    assert abs(_at(r, 5.0)[ROLL]) < 0.05


def test_divergence_reported(setup):
    x0, _ = hover_trim(setup[0])
    x0[ROLL] = math.radians(80)
    r = _run(setup, x0=x0)
    assert r.diverged is True
    assert np.isfinite(r.x).all()


def test_position_step_while_yawed(setup):
    x0, _ = hover_trim(setup[0])
    x0[YAW] = math.pi / 2
    r = _run(setup, x0=x0, t_end=15.0, sp=Setpoint(x=0.5, y=-0.3, yaw=math.pi / 2))
    final = _at(r, 15.0)
    assert abs(final[X] - 0.5) < 0.05
    assert abs(final[Y] + 0.3) < 0.05


def test_large_descent_keeps_motor_above_floor(setup):
    p = setup[0]
    r = _run(setup, t_end=10.0, sp=Setpoint(z=-2.0), noise_std=NOISE, seed=2)
    assert not r.diverged
    assert r.u[:, OMEGA_CMD].min() >= 0.6 * p.hover_omega_rad_s - 1e-9
    assert abs(r.x[-1, Z] + 2.0) < 0.05


def test_large_climb_limited_overshoot(setup):
    r = _run(setup, t_end=15.0, sp=Setpoint(z=3.0))
    assert r.x[:, Z].max() < 3.3
    assert abs(r.x[-1, Z] - 3.0) < 0.05
