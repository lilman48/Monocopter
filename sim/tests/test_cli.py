import shutil

import pytest
import yaml

from monocopter_sim.cli import main


@pytest.fixture
def params_copy(params_dir, tmp_path):
    d = tmp_path / "params"
    shutil.copytree(params_dir, d)
    return d


def _edit_vehicle(d, edit):
    path = d / "vehicle.yaml"
    data = yaml.safe_load(path.read_text())
    edit(data)
    path.write_text(yaml.safe_dump(data))


def _design(d, tmp_path, *extra):
    return main(
        [
            "design",
            "--params-dir", str(d),
            "--header", str(tmp_path / "gains_generated.h"),
            "--figures", str(tmp_path / "figs"),
            *extra,
        ]
    )


def test_report_ok(params_copy):
    assert main(["report", "--params-dir", str(params_copy)]) == 0


def test_report_fails_weak_motor(params_copy):
    _edit_vehicle(
        params_copy,
        lambda d: d["motor"].update(
            thrust_coeff_n_per_rad_s2=d["motor"]["thrust_coeff_n_per_rad_s2"] / 2
        ),
    )
    assert main(["report", "--params-dir", str(params_copy)]) == 1


def test_design_writes_outputs(params_copy, tmp_path):
    assert _design(params_copy, tmp_path) == 0
    assert (tmp_path / "gains_generated.h").exists()
    for name in ("altitude_step.png", "attitude_recovery.png", "position_step.png"):
        png = tmp_path / "figs" / name
        assert png.exists()
        assert png.stat().st_size > 10_000


def test_check_detects_stale(params_copy, tmp_path):
    assert _design(params_copy, tmp_path) == 0
    assert _design(params_copy, tmp_path, "--check") == 0
    _edit_vehicle(params_copy, lambda d: d.update(mass_kg=0.9))
    assert _design(params_copy, tmp_path, "--check") == 1
