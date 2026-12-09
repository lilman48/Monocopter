import math

import numpy as np
import pytest

from monocopter_sim.lqr import (
    design_gains,
    hover_design_model,
    lqr,
    position_design_model,
)
from monocopter_sim.params import load_controller_config, load_vehicle_params


@pytest.fixture
def p(params_dir):
    return load_vehicle_params(params_dir / "vehicle.yaml")


@pytest.fixture
def gains(p, params_dir):
    return design_gains(p, load_controller_config(params_dir / "controller.yaml"))


def test_lqr_double_integrator():
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    K = lqr(A, B, np.eye(2), np.array([[1.0]]))
    np.testing.assert_allclose(K, [[1.0, math.sqrt(3)]], rtol=1e-9)


def test_hover_closed_loop_stable(p, gains):
    A, B = hover_design_model(p)
    assert gains.k_hover.shape == (5, 9)
    assert np.max(np.linalg.eigvals(A - B @ gains.k_hover).real) < 0


def test_hover_gains_symmetric(gains):
    assert gains.k_hover[0, 0] == pytest.approx(-gains.k_hover[2, 0], rel=1e-3)


def test_position_closed_loop_stable(p, gains):
    A, B = position_design_model(p)
    assert gains.k_pos.shape == (2, 6)
    assert np.max(np.linalg.eigvals(A - B @ gains.k_pos).real) < 0
