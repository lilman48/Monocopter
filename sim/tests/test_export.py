import re

import numpy as np
import pytest

from monocopter_sim.export import params_hash, render_gains_header
from monocopter_sim.lqr import design_gains
from monocopter_sim.params import load_controller_config, load_vehicle_params


@pytest.fixture
def rendered(params_dir):
    p = load_vehicle_params(params_dir / "vehicle.yaml")
    cfg = load_controller_config(params_dir / "controller.yaml")
    gains = design_gains(p, cfg)
    h = params_hash(params_dir)
    return gains, h, render_gains_header(gains, p, cfg, h), (p, cfg)


def _initializer(text, name):
    body = re.search(name + r"\[[^=]*=\s*\{(.*?)\};", text, re.S).group(1)
    return np.array([float(v.rstrip("f")) for v in re.findall(r"[-+0-9.e]+f", body)])


def test_header_roundtrip(rendered):
    gains, _, text, _ = rendered
    np.testing.assert_allclose(
        _initializer(text, "K_HOVER").reshape(5, 9), gains.k_hover, rtol=1e-6
    )
    np.testing.assert_allclose(
        _initializer(text, "K_POS").reshape(2, 6), gains.k_pos, rtol=1e-6
    )


def test_header_deterministic(rendered):
    gains, h, text, (p, cfg) = rendered
    assert render_gains_header(gains, p, cfg, h) == text
    assert not re.search(r"\d{4}-\d{2}-\d{2}", text)


def test_header_marks_generated(rendered):
    _, h, text, _ = rendered
    assert "DO NOT EDIT" in text
    assert h in text
    assert len(h) == 12


def test_hash_ignores_windows_line_endings(params_dir, tmp_path):
    for name in ("vehicle.yaml", "controller.yaml"):
        text = (params_dir / name).read_text()
        (tmp_path / name).write_bytes(text.replace("\n", "\r\n").encode())
    assert params_hash(tmp_path) == params_hash(params_dir)
