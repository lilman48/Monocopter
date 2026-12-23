import dataclasses

import pytest

from monocopter_sim.params import load_vehicle_params
from monocopter_sim.sizing import sizing_report, thrust_to_weight


@pytest.fixture
def p(params_dir):
    return load_vehicle_params(params_dir / "vehicle.yaml")


def _check(report, name):
    return next(c for c in report if c.name == name)


def test_thrust_to_weight(p):
    assert thrust_to_weight(p) == pytest.approx(2.42, rel=1e-2)
    assert _check(sizing_report(p), "thrust_to_weight").passed is True


def test_weak_motor_fails(p):
    weak = dataclasses.replace(p, thrust_coeff=p.thrust_coeff / 2)
    assert _check(sizing_report(weak), "thrust_to_weight").passed is False


def test_angular_accel(p):
    report = sizing_report(p)
    assert _check(report, "roll_accel_max").value == pytest.approx(7.96, rel=2e-2)
    assert _check(report, "pitch_accel_max").value == pytest.approx(7.96, rel=2e-2)
    assert _check(report, "yaw_accel_max").value == pytest.approx(16.63, rel=2e-2)
    assert _check(report, "yaw_accel_max").passed is None
