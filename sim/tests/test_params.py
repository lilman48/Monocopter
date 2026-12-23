import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from monocopter_sim.params import load_controller_config, load_vehicle_params


def _write_modified(params_dir: Path, tmp_path: Path, edit) -> Path:
    data = yaml.safe_load((params_dir / "vehicle.yaml").read_text())
    edit(data)
    out = tmp_path / "vehicle.yaml"
    out.write_text(yaml.safe_dump(data))
    return out


def test_loads_repo_files(params_dir):
    p = load_vehicle_params(params_dir / "vehicle.yaml")
    assert p.mass_kg == 0.962
    assert p.duct_area_m2 == pytest.approx(math.pi * 0.131**2 / 4)
    assert p.hover_omega_rad_s == pytest.approx(math.sqrt(0.962 * 9.81 / 1.75e-6))
    expected = 0.962 * 9.81 * 0.00177 * 3.5 / (2 * math.pi * 0.131**2 / 4)
    assert p.vane_lift_per_rad(p.weight_n) == pytest.approx(expected, rel=1e-3)


def test_missing_key_names_it(params_dir, tmp_path):
    path = _write_modified(params_dir, tmp_path, lambda d: d["vanes"].pop("area_m2"))
    with pytest.raises(ValueError, match=r"vanes\.area_m2"):
        load_vehicle_params(path)


def test_mass_in_grams_rejected(params_dir, tmp_path):
    path = _write_modified(params_dir, tmp_path, lambda d: d.update(mass_kg=970))
    with pytest.raises(ValueError) as err:
        load_vehicle_params(path)
    assert "mass_kg" in str(err.value)
    assert "kilograms" in str(err.value)


def test_nonpositive_rejected(params_dir, tmp_path):
    path = _write_modified(
        params_dir, tmp_path, lambda d: d["inertia_kg_m2"].update(zz=0)
    )
    with pytest.raises(ValueError, match=r"inertia_kg_m2\.zz"):
        load_vehicle_params(path)


def test_controller_config(params_dir):
    cfg = load_controller_config(params_dir / "controller.yaml")
    assert cfg.rate_hz == 200
    assert cfg.hover_max_state.shape == (9,)
    np.testing.assert_allclose(cfg.hover_max_input, [0.1745] * 4 + [600])
