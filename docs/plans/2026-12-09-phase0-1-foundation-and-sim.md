# Phase 0–1: Repo Foundation and Simulation v0 — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A portfolio-ready repo skeleton plus a Python simulation that models the monocopter from one parameter file, designs its LQR controllers, proves in a nonlinear sim that it hovers, and exports the gains as a C header for the future firmware.

**Architecture:** A pip-installable package `monocopter_sim` in `sim/` reads `params/vehicle.yaml` (physical vehicle, filled from CAD/bench tests later) and `params/controller.yaml` (weights, limits). Pure functions for dynamics, linearization and LQR design; one `CascadedController` class that mirrors what the firmware will run; a fixed-step simulator; a CLI that prints a sizing report and regenerates gains, header and figures.

**Tech Stack:** Python ≥ 3.11, numpy, scipy, PyYAML, matplotlib (Agg), pytest, GitHub Actions.

**Spec:** `docs/design/2026-12-09-monocopter-design.md` (phases 0 and 1). Later phases get their own plans.

## Global Constraints

- No MATLAB; everything Python. Runs on Windows/macOS/Linux (owner uses two machines).
- One source of truth for vehicle numbers: `params/vehicle.yaml`. Code never hard-codes vehicle values.
- Gains are never hand-copied: firmware gets them only from the generated `firmware/include/gains_generated.h`.
- SI units everywhere; key names carry the unit (`mass_kg`, `omega_max_rad_s`).
- Control rate 200 Hz (`dt = 0.005 s`).
- Credit SolidGeek/SingleRotorUAV (MIT) in README; copy no code or CAD from it.
- Estimated parameters are labelled `ESTIMATE` in the YAML until replaced by CAD/bench values.

### Conventions (decided here; every task uses them)

- **Frames:** world z up. Body z along the motor axis, pointing out the top.
- **Full state** `x` (13): `[x, y, z, vx, vy, vz, roll, pitch, yaw, p, q, r, omega]` — position and velocity in world frame, ZYX Euler angles (rad), body rates (rad/s), combined motor speed (rad/s). Index constants live in `dynamics.py`.
- **Input** `u` (5): `[a1, a2, a3, a4, omega_cmd]` — vane angles (rad), motor speed command (rad/s).
- **Thrust:** `T = thrust_coeff * omega**2` (both motors together), along body +z. Motor: `d(omega)/dt = (omega_cmd - omega) / time_constant`.
- **Vane lift** (momentum theory, exhaust speed² = T/(ρ·A_duct)): `L_i = T * vane_area * lift_slope / (2 * duct_area) * a_i`.
- **Vane geometry:** vane i (1..4) sits at angle `θ_i = (i-1)·90°` about body z. Position `p_i = (r cosθ_i, r sinθ_i, -l)`, force direction `d_i = (-sinθ_i, cosθ_i, 0)`; force `F_i = L_i d_i`, torque `p_i × F_i`. Here `r = radius_from_axis_m`, `l = arm_below_com_m`. Result: all vanes +a → pure +yaw; `a1 = -a3` → roll; `a2 = -a4` → pitch.
- **Design model** neglects motor lag (`omega = omega_cmd`), as the reference thesis did (τ ≈ 35 ms); the nonlinear sim includes it.
- **Hover controller state** (9): `[roll, pitch, yaw, p, q, r, z, vz, z_int]` → outputs (5) in `u` order. `z_int = ∫(z - z_sp) dt`.
- **Position controller state** (6): `[ex, ey, evx, evy, ex_int, ey_int]` in the yaw-aligned frame → `[roll_sp, pitch_sp]`. Small-angle model at yaw 0: `ẍ = g·pitch`, `ÿ = -g·roll`.
- Control law everywhere: `u = u_trim - K @ (state - setpoint_state)`, then clamp.

## Review Focus

1. **YAML typed by a person** — a missing key or a value in the wrong unit (mass in grams) must fail with a message naming the key, not produce a nonsense sim. → Task 2.
2. **Yaw near ±180°** — yaw 3.1 with setpoint −3.1 is a 0.08 rad error, not 6.2. → Task 5.
3. **Integrator windup** — a vehicle sitting on the ground with an altitude setpoint must not build an unbounded integral. → Task 5.
4. **Large disturbances** — a sim started far from hover must end with `diverged=True` and finite arrays, never NaN plots or a hang. → Task 6.
5. **Two machines, one header** — regenerating gains on either machine must give byte-identical output (no timestamps), and CI must catch a stale header. → Task 7.

---

### Task 1: Repo skeleton, Python package and CI

**Files:**
- Create: `README.md` (replace), `LICENSE`, `.gitignore`, `cad/README.md`, `params/README.md`, `firmware/README.md`, `tools/README.md`, `docs/images/.gitkeep`
- Create: `sim/pyproject.toml`, `sim/src/monocopter_sim/__init__.py`, `sim/tests/conftest.py`, `sim/tests/test_package.py`
- Create: `.github/workflows/sim.yml`

**Interfaces:**
- Produces: importable `monocopter_sim` with `__version__ = "0.1.0"`; pytest fixture `params_dir() -> pathlib.Path` (repo `params/`) in `conftest.py`.

- [ ] **Step 1: Write the failing test** — `test_package.py::test_version`: `import monocopter_sim; assert monocopter_sim.__version__ == "0.1.0"`.
- [ ] **Step 2: Run it** — `pytest sim/tests -v` → FAIL (module not found).
- [ ] **Step 3: Create the package** — `pyproject.toml` (setuptools, `src/` layout, deps `numpy`, `scipy`, `pyyaml`, `matplotlib`; extra `dev = ["pytest"]`; `requires-python = ">=3.11"`), `__init__.py`, `conftest.py`. Install: `pip install -e "sim[dev]"`.
- [ ] **Step 4: Run it** — `pytest sim/tests -v` → PASS.
- [ ] **Step 5: Repo files.**
  - `README.md`: portfolio front page skeleton with sections *Hero render (placeholder)*, *What it is* (2–3 sentences), *How it flies* (duct, coaxial motors, four vanes), *Design* (link to Onshape — placeholder), *Simulation*, *Build log*, *Status* (phase table from the spec), *Credits* (SolidGeek/SingleRotorUAV, MIT, as inspiration).
  - `LICENSE`: MIT, copyright "2026 lilman48".
  - `.gitignore`: Python, venvs, `.pytest_cache`, PlatformIO `.pio/`, OS junk.
  - `cad/README.md`: where the Onshape link goes; how to export STEP/STL and renders; how to read Mass Properties (mass, center of mass, inertia about the COM) into `params/vehicle.yaml`.
  - `params/README.md`: what each file holds and that `ESTIMATE` values must be replaced.
  - `firmware/README.md`, `tools/README.md`: one line each — "coming in phase 2/4".
- [ ] **Step 6: CI** — `.github/workflows/sim.yml`: on push and pull_request; ubuntu-latest, Python 3.11; `pip install -e "sim[dev]"`; `pytest sim/tests`. (Task 7 adds the header check.)
- [ ] **Step 7: Commit** — `git add -A && git commit -m "Add repo skeleton, sim package and CI"`.

### Task 2: Vehicle and controller parameters

**Files:**
- Create: `params/vehicle.yaml`, `params/controller.yaml`, `sim/src/monocopter_sim/params.py`
- Test: `sim/tests/test_params.py`

**Interfaces:**
- Produces:
  - `@dataclass(frozen=True) VehicleParams` with fields `mass_kg, inertia_kg_m2 (np.ndarray shape (3,) = [xx,yy,zz]), thrust_coeff, motor_time_constant_s, omega_max_rad_s, duct_inner_diameter_m, vane_area_m2, vane_lift_slope_per_rad, vane_arm_below_com_m, vane_radius_from_axis_m, vane_max_angle_rad, gravity_m_s2, air_density_kg_m3`; properties `weight_n`, `duct_area_m2`, `hover_omega_rad_s`; method `vane_lift_per_rad(thrust_n: float) -> float`.
  - `@dataclass(frozen=True) ControllerConfig` with `rate_hz: float`, `hover_max_state: np.ndarray (9,)`, `hover_max_input: np.ndarray (5,)`, `pos_max_state: np.ndarray (6,)`, `pos_max_input: np.ndarray (2,)`, `tilt_max_rad`, `z_int_limit`, `xy_int_limit`.
  - `load_vehicle_params(path: Path) -> VehicleParams`, `load_controller_config(path: Path) -> ControllerConfig`. Both raise `ValueError` on bad input.

`params/vehicle.yaml` (all marked `# ESTIMATE` with a one-line source note):

```yaml
mass_kg: 0.97                      # reference build weighed 0.968 kg
inertia_kg_m2: {xx: 0.009, yy: 0.009, zz: 0.004}   # cylinder approx.
motor:
  thrust_coeff_n_per_rad_s2: 1.75e-6   # 2 × ~1.2 kgf at ~35k rpm
  time_constant_s: 0.035               # reference thesis
  omega_max_rad_s: 3665
duct: {inner_diameter_m: 0.13}
vanes:
  area_m2: 0.0018
  lift_slope_per_rad: 3.5
  arm_below_com_m: 0.10
  radius_from_axis_m: 0.035
  max_angle_rad: 0.1745              # ±10°, linear lift region
environment: {gravity_m_s2: 9.81, air_density_kg_m3: 1.225}
```

`params/controller.yaml` — Bryson's-rule maximum deviations (`Q_ii = 1/max²`, `R_ii = 1/max²`):

```yaml
rate_hz: 200
hover:
  max_state: {roll: 0.05, pitch: 0.05, yaw: 0.2, p: 0.5, q: 0.5, r: 1.0, z: 0.1, vz: 0.5, z_int: 0.2}
  max_input: {vane: 0.1745, omega: 600}
position:
  max_state: {x: 0.3, y: 0.3, vx: 0.5, vy: 0.5, x_int: 0.5, y_int: 0.5}
  max_input: {tilt: 0.1}
limits: {tilt_max_rad: 0.1, z_int_limit: 0.5, xy_int_limit: 0.6}
```

- [ ] **Step 1: Write failing tests** in `test_params.py`:
  - `test_loads_repo_files(params_dir)`: `p.mass_kg == 0.97`; `p.duct_area_m2 == approx(π·0.13²/4)`; `p.hover_omega_rad_s == approx(sqrt(0.97·9.81/1.75e-6))`; `p.vane_lift_per_rad(p.weight_n) == approx(9.5157·0.0018·3.5/(2·0.013273), rel=1e-3)` (≈ 2.258).
  - `test_missing_key_names_it(tmp_path)`: YAML without `vanes.area_m2` → `ValueError` whose message contains `"vanes.area_m2"`.
  - `test_mass_in_grams_rejected(tmp_path)`: `mass_kg: 970` → `ValueError` containing `"mass_kg"` and `"kilograms"` (accepted range 0.1–5).
  - `test_nonpositive_rejected(tmp_path)`: `inertia_kg_m2.zz: 0` → `ValueError` containing `"inertia_kg_m2.zz"`.
  - `test_controller_config(params_dir)`: `rate_hz == 200`, `hover_max_state.shape == (9,)`, `hover_max_input` equals `[0.1745]*4 + [600]`.
- [ ] **Step 2: Run** — `pytest sim/tests/test_params.py -v` → FAIL.
- [ ] **Step 3: Write the two YAML files and `params.py`.** Use `yaml.safe_load`; a small helper walks dotted keys so error messages name the full path.
- [ ] **Step 4: Run** → PASS.
- [ ] **Step 5: Commit** — `"Add vehicle/controller parameter files and loader"`.

### Task 3: Nonlinear dynamics

**Files:**
- Create: `sim/src/monocopter_sim/dynamics.py`
- Test: `sim/tests/test_dynamics.py`

**Interfaces:**
- Consumes: `VehicleParams`.
- Produces: index constants `X, Y, Z, VX, VY, VZ, ROLL, PITCH, YAW, P, Q, R, OMEGA` (0..12), `N_STATE = 13`, `N_INPUT = 5`, `OMEGA_CMD = 4`;
  `rotation_matrix(roll, pitch, yaw) -> np.ndarray (3,3)` (body→world, ZYX);
  `vane_wrench(thrust_n: float, vanes_rad: np.ndarray (4,), p) -> tuple[np.ndarray (3,), np.ndarray (3,)]` (body force, body torque);
  `state_derivative(x: np.ndarray, u: np.ndarray, p, motor_lag: bool = True) -> np.ndarray (13,)`;
  `hover_trim(p) -> tuple[np.ndarray (13,), np.ndarray (5,)]` (level, at origin, `omega = omega_cmd = hover_omega`).

- [ ] **Step 1: Write failing tests** (`p` from the repo YAML, `T = p.weight_n`, `L = p.vane_lift_per_rad(T) * 0.1`, `l = 0.10`, `r = 0.035`):
  - `test_hover_trim_is_equilibrium`: `state_derivative(*hover_trim(p), p)` ≈ 0, `atol=1e-9`.
  - `test_free_fall`: level, `omega = omega_cmd = 0` → `dx[VZ] == approx(-9.81)`.
  - `test_double_thrust_climbs`: `omega = omega_cmd = hover·√2` → `dx[VZ] == approx(+9.81)`.
  - `test_pitch_moves_forward`: hover thrust, pitch 0.1 → `dx[VX] == approx(9.81·sin 0.1)`, `dx[VZ] == approx(9.81·(cos 0.1 − 1))`.
  - `test_all_vanes_yaw`: `vane_wrench(T, [0.1]*4)` → torque `≈ (0, 0, 4·r·L)`, force ≈ 0.
  - `test_roll_pair`: vanes `[0.1, 0, -0.1, 0]` → torque `≈ (2·l·L, 0, 0)`.
  - `test_pitch_pair`: vanes `[0, 0.1, 0, -0.1]` → torque `≈ (0, 2·l·L, 0)`.
  - `test_motor_lag`: `omega = 0`, `omega_cmd = hover` → `dx[OMEGA] == approx(hover / 0.035)`; with `motor_lag=False`, `dx[OMEGA] == 0` and `dx[VZ] == approx(0)` (thrust uses the command).
  - `test_euler_kinematics`: level, `p = 1` → `dx[ROLL] == approx(1)`.
- [ ] **Step 2: Run** → FAIL.
- [ ] **Step 3: Implement.** Translational: `v̇ = R·(F_body + [0,0,T])/m − [0,0,g]`. Rotational: Euler's equations with diagonal inertia, `ω̇ = J⁻¹(τ − ω × Jω)`. Euler-angle rates from body rates with the standard ZYX matrix. Vane drag is neglected in v0 (note it in the docstring).
- [ ] **Step 4: Run** → PASS.
- [ ] **Step 5: Commit** — `"Add nonlinear 6-DOF monocopter dynamics"`.

### Task 4: Sizing report

**Files:**
- Create: `sim/src/monocopter_sim/sizing.py`
- Test: `sim/tests/test_sizing.py`

**Interfaces:**
- Consumes: `VehicleParams`.
- Produces: `@dataclass Check(name: str, value: float, unit: str, threshold: float | None, passed: bool | None)`; `thrust_to_weight(p) -> float`; `sizing_report(p) -> list[Check]` with checks named `"thrust_to_weight"` (threshold 2.0), `"roll_accel_max"`, `"pitch_accel_max"`, `"yaw_accel_max"` (informational, `threshold=None`, `passed=None`). Max angular accel at hover thrust with vanes at `vane_max_angle_rad`: roll/pitch `2·l·L_max / J`, yaw `4·r·L_max / Jzz`.

- [ ] **Step 1: Write failing tests:**
  - `test_thrust_to_weight`: repo params → `approx(2.47, rel=1e-2)`; the check passes.
  - `test_weak_motor_fails`: `dataclasses.replace(p, thrust_coeff=p.thrust_coeff/2)` → the `thrust_to_weight` check has `passed is False`.
  - `test_angular_accel`: `roll_accel_max ≈ 8.76` and `yaw_accel_max ≈ 13.8` (`rel=2e-2`).
- [ ] **Step 2: Run** → FAIL. **Step 3: Implement.** **Step 4: Run** → PASS.
- [ ] **Step 5: Commit** — `"Add sizing checks"`.

### Task 5: Controller design and the cascaded controller

**Files:**
- Create: `sim/src/monocopter_sim/lqr.py`, `sim/src/monocopter_sim/controller.py`
- Test: `sim/tests/test_lqr.py`, `sim/tests/test_controller.py`

**Interfaces:**
- Consumes: `VehicleParams`, `ControllerConfig`, `state_derivative`, `hover_trim`.
- Produces:
  - `lqr(A, B, Q, R) -> np.ndarray` (continuous, via `scipy.linalg.solve_continuous_are`).
  - `linearize(f: Callable[[np.ndarray, np.ndarray], np.ndarray], x0, u0, eps=1e-6) -> tuple[A, B]` (central differences).
  - `hover_design_model(p) -> tuple[A (9,9), B (9,5)]` — from `linearize` of `state_derivative(..., motor_lag=False)` at trim, rows/cols for `[roll, pitch, yaw, p, q, r, z, vz]`, augmented with `ż_int = z`.
  - `position_design_model(p) -> tuple[A (6,6), B (6,2)]` — `ẍ = g·pitch`, `ÿ = −g·roll`, plus integrators.
  - `@dataclass(frozen=True) Gains(k_hover (5,9), k_pos (2,6), u_trim (5,))`; `design_gains(p, cfg) -> Gains`.
  - `@dataclass Setpoint(x=0.0, y=0.0, z=0.0, yaw=0.0)`.
  - `class CascadedController(p, gains, cfg)`: `reset()`; `step(x_meas: np.ndarray (13,), sp: Setpoint, dt: float) -> np.ndarray (5,)`; attributes `attitude_setpoint: tuple[float, float]` (roll_sp, pitch_sp), `z_int: float`, `xy_int: np.ndarray (2,)`.

`step` logic, in order: rotate world position and velocity errors by −yaw into the yaw-aligned frame → integrate the xy errors (clamp to `±xy_int_limit`) → `[roll_sp, pitch_sp] = −k_pos @ e_pos`, clamp `±tilt_max_rad` → yaw error wrapped to [−π, π] → integrate `z − z_sp` (clamp `±z_int_limit`) → `u = u_trim − k_hover @ e_hover` → clamp vanes to `±vane_max_angle_rad`, `omega_cmd` to `[0, omega_max_rad_s]`.

- [ ] **Step 1: Write failing tests:**
  - `test_lqr_double_integrator`: `A=[[0,1],[0,0]]`, `B=[[0],[1]]`, `Q=I`, `R=[[1]]` → `K ≈ [[1, √3]]`.
  - `test_hover_closed_loop_stable`: `max(real(eig(A − B·k_hover))) < 0`; `k_hover.shape == (5, 9)`.
  - `test_hover_gains_symmetric`: `k_hover[0, 0] ≈ −k_hover[2, 0]` (vanes 1 and 3 act oppositely on roll), `rel=1e-3`.
  - `test_position_closed_loop_stable`: same check for `k_pos`, shape `(2, 6)`.
  - `test_at_setpoint_outputs_trim`: trim state, `Setpoint()` → `step` returns `u_trim` (`atol=1e-9`).
  - `test_yaw_wrap`: the output for yaw 3.1 / sp −3.1 equals the output for yaw `6.2 − 2π` (≈ −0.083) / sp 0 (`atol=1e-9`).
  - `test_yaw_frame`: yaw `π/2`, x = −1 (sp x = 0) → `|roll_sp| > 0.01` and `|pitch_sp| < 1e-9`.
  - `test_integrator_clamped`: z = 0, sp z = 1, 20 000 steps of 0.005 s → `|z_int| ≤ 0.5`; tilted error held → `|xy_int| ≤ 0.6`.
  - `test_outputs_clamped`: roll error 1 rad → every vane within `±0.1745`; `0 ≤ omega_cmd ≤ 3665`.
- [ ] **Step 2: Run** → FAIL. **Step 3: Implement.** **Step 4: Run** → PASS.
- [ ] **Step 5: Commit** — `"Add LQR design and cascaded controller"`.

### Task 6: Closed-loop simulator

**Files:**
- Create: `sim/src/monocopter_sim/simulate.py`
- Test: `sim/tests/test_simulate.py`

**Interfaces:**
- Consumes: `state_derivative`, `hover_trim`, `CascadedController`, `Setpoint`, `Gains`.
- Produces: `@dataclass SimResult(t (N,), x (N,13), u (N,5), setpoints: list[Setpoint], diverged: bool)`;
  `simulate(p, cfg, gains, x0: np.ndarray, t_end: float, setpoint_fn: Callable[[float], Setpoint], noise_std: dict[str, float] | None = None, seed: int = 0, plant_dt: float = 0.001, control_delay_s: float = 0.0) -> SimResult`.
  `control_delay_s` holds each computed command back before it reaches the plant (models sensor + actuator latency).
  Plant: RK4 at `plant_dt`. Controller: every `1/rate_hz`, zero-order hold. `noise_std` keys: `"angle"`, `"rate"`, `"z"`, `"xy"`, `"vel"` (Gaussian on the measured state, `numpy.random.default_rng(seed)`). Divergence: |roll| or |pitch| > 1.2 rad, or a non-finite state → stop early, `diverged=True`, arrays cut at the last finite sample.

- [ ] **Step 1: Write failing tests** (repo params; `gains = design_gains(p, cfg)`):
  - `test_holds_hover`: trim start, 5 s → `|z| < 1e-3` throughout, not diverged.
  - `test_altitude_step`: sp z = 0.5 → at t = 8 s, `|z − 0.5| < 0.02`.
  - `test_attitude_recovery`: start roll 10° → at t = 5 s, `|roll| < 0.02`.
  - `test_position_step`: sp x = 0.5 → at t = 15 s, `|x − 0.5| < 0.05`.
  - `test_with_noise`: noise `{"angle": 0.005, "rate": 0.02, "z": 0.01, "xy": 0.02, "vel": 0.05}`, hover 10 s → not diverged, final `|z| < 0.05`; two runs with `seed=1` are equal arrays.
  - `test_with_delay`: `control_delay_s=0.01`, start roll 10° → not diverged, at t = 5 s `|roll| < 0.05`.
  - `test_divergence_reported`: start roll 80° → `diverged is True` and `np.isfinite(result.x).all()`.
- [ ] **Step 2: Run** → FAIL. **Step 3: Implement.**
- [ ] **Step 4: Run** → PASS. If a performance test fails, tune `params/controller.yaml` (not the test thresholds) and note the change in the commit message.
- [ ] **Step 5: Commit** — `"Add closed-loop simulator"`.

### Task 7: Gain header export

**Files:**
- Create: `sim/src/monocopter_sim/export.py`, `firmware/include/gains_generated.h` (generated)
- Test: `sim/tests/test_export.py`

**Interfaces:**
- Consumes: `Gains`, `VehicleParams`, `ControllerConfig`.
- Produces: `render_gains_header(gains, p, cfg, source_hash: str) -> str`; `params_hash(params_dir: Path) -> str` (SHA-256 of `vehicle.yaml` + `controller.yaml` bytes, first 12 hex chars).
  The header contains: `#pragma once`, a `// GENERATED by monocopter_sim — DO NOT EDIT` line with the params hash, and `constexpr float` values `K_HOVER[5][9]`, `K_POS[2][6]`, `U_TRIM[5]`, `VANE_MAX_RAD`, `OMEGA_MAX_RAD_S`, `TILT_MAX_RAD`, `Z_INT_LIMIT`, `XY_INT_LIMIT`, `CONTROL_RATE_HZ`. Numbers use `%.9e` followed by `f`. No timestamps.

- [ ] **Step 1: Write failing tests:**
  - `test_header_roundtrip`: parse every float out of the `K_HOVER` initializer → equals `gains.k_hover` (`rel=1e-6`).
  - `test_header_deterministic`: two renders → identical strings; the text contains no date pattern (`\d{4}-\d{2}-\d{2}`).
  - `test_header_marks_generated`: contains `"DO NOT EDIT"` and the hash.
- [ ] **Step 2: Run** → FAIL. **Step 3: Implement.** **Step 4: Run** → PASS.
- [ ] **Step 5: Commit** — `"Add gain header export"`.

### Task 8: CLI, figures and simulation write-up

**Files:**
- Create: `sim/src/monocopter_sim/cli.py`, `sim/src/monocopter_sim/__main__.py`, `sim/src/monocopter_sim/plots.py`, `docs/simulation.md`, `docs/images/sim/*.png` (generated), `firmware/include/gains_generated.h` (generated)
- Modify: `README.md` (Simulation section), `.github/workflows/sim.yml` (add header check)
- Test: `sim/tests/test_cli.py`

**Interfaces:**
- Consumes: everything above.
- Produces: `main(argv: list[str] | None = None) -> int`, run as `python -m monocopter_sim`:
  - `report [--params-dir params]` → prints the sizing table; returns 0 if every check with a threshold passes, otherwise 1.
  - `design [--params-dir params] [--header firmware/include/gains_generated.h] [--figures docs/images/sim] [--check]` → designs gains, writes the header, runs the three scenarios (altitude step, attitude recovery, position step) and saves `altitude_step.png`, `attitude_recovery.png`, `position_step.png`. With `--check`, it writes nothing and returns 1 if the header on disk differs from a fresh render (prints "gains_generated.h is stale — run: python -m monocopter_sim design").
  - `plots.py`: `plot_result(result: SimResult, title: str, path: Path) -> None` (matplotlib Agg; position, attitude and actuator panels; axis labels with units).

- [ ] **Step 1: Write failing tests** (copy the repo `params/` into `tmp_path`):
  - `test_report_ok`: `main(["report", "--params-dir", d]) == 0`.
  - `test_report_fails_weak_motor`: halve `thrust_coeff_n_per_rad_s2` in the copy → returns 1.
  - `test_design_writes_outputs`: `design` into `tmp_path` → header exists; the three PNGs exist and are > 10 kB.
  - `test_check_detects_stale`: after `design`, `--check` returns 0; after editing `mass_kg` in the copy, `--check` returns 1.
- [ ] **Step 2: Run** → FAIL. **Step 3: Implement.** **Step 4: Run** → PASS.
- [ ] **Step 5: Generate real outputs** — from the repo root run `python -m monocopter_sim report` (expect T/W ≈ 2.47, PASS), then `python -m monocopter_sim design`. Look at all three PNGs: responses settle and the actuators stay inside their limits.
- [ ] **Step 6: Write-up** — `docs/simulation.md` (plain language, for a non-engineer reader): what the model includes and leaves out (vane drag, ground effect, battery sag), the parameter file and which values are still estimates, how LQR was used, the three figures with one-sentence captions, and the next step (replace estimates with CAD and thrust-stand numbers). Link it from the README's Simulation section with the altitude-step figure inline.
- [ ] **Step 7: CI** — add `python -m monocopter_sim design --check` after pytest in `sim.yml`.
- [ ] **Step 8: Full verification** — `pytest sim/tests -v` all PASS; `python -m monocopter_sim design --check` returns 0.
- [ ] **Step 9: Commit and push** — `"Add sim CLI, figures and simulation write-up"`; `git push`.
