"""Software-in-the-loop: the C++ flight controller must match the Python one.

Compiles firmware/lib/core/src/controller.cpp (with the generated gains) into
a shared library, then:
1. feeds both controllers the same states along a simulated flight and
   compares every output;
2. flies the nonlinear simulation with the C++ controller in the loop.

Skipped if no C++ compiler is installed.
"""

from __future__ import annotations

import ctypes
import math
import shutil
import subprocess

import numpy as np
import pytest

from monocopter_sim import dynamics as dyn
from monocopter_sim.controller import CascadedController, Setpoint
from monocopter_sim.lqr import design_gains
from monocopter_sim.params import load_controller_config, load_vehicle_params
from monocopter_sim.simulate import _rk4

from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
FW = REPO_ROOT / "firmware"
CXX = shutil.which("g++") or shutil.which("clang++")
pytestmark = pytest.mark.skipif(CXX is None, reason="no C++ compiler")


@pytest.fixture(scope="module")
def sil(tmp_path_factory):
    out = tmp_path_factory.mktemp("sil") / "libsil.so"
    core = FW / "lib" / "core" / "src"
    subprocess.run(
        [CXX, "-std=c++17", "-O2", "-shared", "-fPIC", f"-I{core}", f"-I{FW / 'include'}",
         str(FW / "test_host" / "sil_api.cpp"), str(core / "controller.cpp"), "-o", str(out)],
        check=True,
    )
    lib = ctypes.CDLL(str(out))
    dp = ctypes.POINTER(ctypes.c_double)
    lib.sil_step.argtypes = [dp, dp, ctypes.c_double, dp]
    lib.sil_reset.argtypes = []
    return lib


def _cstep(lib, x, sp: Setpoint, dt):
    xa = np.ascontiguousarray(x, dtype=np.float64)
    spa = np.array([sp.x, sp.y, sp.z, sp.yaw], dtype=np.float64)
    u = np.zeros(5)
    d = ctypes.POINTER(ctypes.c_double)
    lib.sil_step(xa.ctypes.data_as(d), spa.ctypes.data_as(d), dt, u.ctypes.data_as(d))
    return u


@pytest.fixture(scope="module")
def setup(params_dir_module):
    p = load_vehicle_params(params_dir_module / "vehicle.yaml")
    cfg = load_controller_config(params_dir_module / "controller.yaml")
    return p, cfg, design_gains(p, cfg)


@pytest.fixture(scope="module")
def params_dir_module():
    return REPO_ROOT / "params"


def _setpoint(t):
    return Setpoint(x=0.4 if t > 1 else 0.0, y=-0.2 if t > 2 else 0.0,
                    z=0.5 if t > 0.5 else 0.0, yaw=3.0 if t > 3 else 0.0)


def test_outputs_match_python(sil, setup):
    p, cfg, gains = setup
    py = CascadedController(p, gains, cfg)
    sil.sil_reset()
    dt = 1.0 / cfg.rate_hz
    x, _ = dyn.hover_trim(p)
    x[dyn.ROLL] = math.radians(6)
    x[dyn.YAW] = 3.1  # near the +-pi seam
    worst = 0.0
    for k in range(int(6.0 / dt)):
        sp = _setpoint(k * dt)
        u_py = py.step(x, sp, dt)
        u_c = _cstep(sil, x, sp, dt)
        scale = np.array([p.vane_max_angle_rad] * 4 + [p.omega_max_rad_s])
        worst = max(worst, float(np.max(np.abs(u_py - u_c) / scale)))
        for _ in range(5):  # fly the Python-controlled plant
            x = _rk4(x, u_py, p, dt / 5)
    # float32 vs float64: agree to well under 0.1% of each actuator's range
    assert worst < 1e-3


def test_cpp_controller_flies_the_sim(sil, setup):
    p, cfg, _ = setup
    sil.sil_reset()
    dt = 1.0 / cfg.rate_hz
    x, _ = dyn.hover_trim(p)
    x[dyn.ROLL] = math.radians(10)
    x[dyn.PITCH] = math.radians(-5)
    for k in range(int(8.0 / dt)):
        u = _cstep(sil, x, _setpoint(k * dt), dt)
        for _ in range(5):
            x = _rk4(x, u, p, dt / 5)
        assert abs(x[dyn.ROLL]) < 0.5 and abs(x[dyn.PITCH]) < 0.5
    assert x[dyn.Z] == pytest.approx(0.5, abs=0.05)
    assert abs(math.remainder(x[dyn.YAW] - 3.0, 2 * math.pi)) < 0.05
