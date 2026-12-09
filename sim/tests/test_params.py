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
    assert p.mass_kg == 0.97
    assert p.duct_area_m2 == pytest.approx(math.pi * 0.13**2 / 4)
    assert p.hover_omega_rad_s == pytest.approx(math.sqrt(0.97 * 9.81 / 1.75e-6))
    expected = 9.5157 * 0.0018 * 3.5 / (2 * 0.013273)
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


@pytest.mark.parametrize(
    "section, key, value, hint",
    [
        ("vanes", "max_angle_rad", 10, "radians"),
        ("duct", "inner_diameter_m", 130, "metres"),
        ("vanes", "arm_below_com_m", 100, "metres"),
        ("motor", "omega_max_rad_s", 35000, "rad/s"),
        ("inertia_kg_m2", "xx", 90, "kg*m^2"),
    ],
)
def test_wrong_unit_rejected(params_dir, tmp_path, section, key, value, hint):
    path = _write_modified(params_dir, tmp_path, lambda d: d[section].update({key: value}))
    with pytest.raises(ValueError) as err:
        load_vehicle_params(path)
    assert f"{section}.{key}" in str(err.value)
    assert hint in str(err.value)


def test_tilt_in_degrees_rejected(params_dir, tmp_path):
    data = yaml.safe_load((params_dir / "controller.yaml").read_text())
    data["limits"]["tilt_max_rad"] = 10
    path = tmp_path / "controller.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError) as err:
        load_controller_config(path)
    assert "limits.tilt_max_rad" in str(err.value)
    assert "radians" in str(err.value)
