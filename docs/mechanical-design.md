# Mechanical design

The airframe finishes the design started in Onshape: Adam's capsule-shaped
**electronics pod** (domed cap, dark middle shell, tail cone, core plate with
the avionics box, battery cage and IMU underneath) now sits on four pylons
above a **ducted coaxial rotor**, with four **thrust vanes** in the exhaust and
four **landing legs**. Every dimension lives in one file,
[`cad/src/dims.py`](../cad/src/dims.py); the model rebuilds from it in about a
minute (`cd cad && python src/build.py`).

![Hero render](../cad/renders/hero.png)

## Layout, top to bottom

| Zone | What's there | Why it's there |
|---|---|---|
| Pod (z = 222–393 mm, tether eye to 413 mm) | tether eye, avionics box (Teensy 4.1, receiver, 5 V BEC), core plate, battery standing upright in a 4-rail cage, BNO085 IMU under the cage on the axis | Heavy, compact, symmetric: keeps the centre of mass on the axis. The dome lifts off (one nut) for USB and microSD access |
| Inlet gap (z = 199–267 mm) | four pylons | Air enters sideways through the 68 mm gap: its "curtain" area is 2.1× the duct area, so the inlet speed stays low. The pod's tail cone points into the duct like a spinner and guides the flow |
| Duct (z = 55–199 mm) | 131 mm bore, rounded 12 mm inlet lip, two 5" props 76 mm apart, motor hub with the ESC between the motors | The duct recovers the tip losses of an open prop; counter-rotating props cancel each other's torque |
| Vanes (z = 57–87 mm) | four NACA 0012 vanes, hinged at quarter chord, each on its own servo outside the wall | Deflecting the exhaust makes side forces below the centre of mass → roll, pitch and (all four together) yaw |
| Legs (z = 0–135 mm) | four swept legs with ball feet, between the vanes; leg 1 carries the rangefinder and optical-flow sensor | Footprint 290 mm across; sensors look straight down from outside the jet |

![Section view](../cad/renders/section.png)

## Parts

| Part | Qty | Material | Mass each | Notes |
|---|---:|---|---:|---|
| `duct` | 1 | PETG | 178 g | upright; 1.6 mm wall + 3 hoop rings; servo cradles and leg/strut bosses printed in |
| `motor_hub` | 1 | PETG (CF-PETG if you have it) | 25 g | two motor plates (16×16 M3) with a 12 mm ESC bay between, four streamlined struts |
| `vane` | 4 | PETG, 100 % infill | 6 g | NACA 0012, 30 mm chord × 59 mm span; root stub turns in a 13 mm wall port, servo horn screws to its end |
| `leg` / `leg_with_sensor_bracket` | 3 + 1 | PETG | 14–18 g | print on their side |
| `pylon` | 4 | PETG | 10 g | elliptical section, foot on the lip skirt, head on the pod shell |
| `pod_shell` | 1 | PETG | 45 g | the structural ring: carries the core plate, the pylons and the tail |
| `pod_dome`, `pod_bowl` | 1 + 1 | PETG or LW-PLA | 26 g, 28 g | fairings (0.9 mm walls); 6 cooling holes near the tail tip |
| `core_plate` | 1 | PETG | 34 g | plate + battery cage + IMU pad + M8 tether boss, one print |
| `avionics_box` | 1 | PETG | 18 g | USB and microSD windows at the ends |

STEP files for every part and the full coloured assembly are in
[`cad/step/`](../cad/step/) (import the assembly into Onshape to keep working
there); print-ready STL files are in [`cad/stl/`](../cad/stl/).

## Engineering checks

All numbers below are recomputed by the code: the clearances by
[`cad/src/checks.py`](../cad/src/checks.py) (also run on every push), the
vehicle numbers by `python -m monocopter_sim report`.

### Mass and balance

From the CAD model: **962 g all-up** = 477 g printed + 357 g bought parts +
128 g allowance for wires, connectors, screws and inserts (the reference
build gained ~140 g of wiring between CAD and reality, so the allowance is
deliberately generous). Full table: [`cad/mass_properties.md`](../cad/mass_properties.md).

- **Centre of mass:** 0.7 mm off the axis (limit ±2 mm), 210 mm above the floor.
  The battery leads run down opposite pylons (+ on pylon 1, − on pylon 3) and
  the signal harnesses down the other two, so even the wiring is symmetric.
- **Inertia about the COM:** Ixx = Iyy = 0.0113 kg·m², Izz = 0.0030 kg·m².
  Cross terms are under 1 % of these, so the simulation's diagonal-inertia
  assumption holds.
- **Weight savings made:** duct wall 2.0 → 1.6 mm with hoop rings (−28 g),
  fairing walls 1.2 → 0.9 mm (−17 g), leg mounting bosses instead of full-height
  pads (−18 g), lightened core plate (−10 g).

### Thrust

| Quantity | Value | How |
|---|---:|---|
| Weight | 9.44 N | 0.962 kg × 9.81 |
| Max thrust (both motors) | 23.5 N | k·ω²max, ESTIMATE until the thrust stand |
| Thrust-to-weight | **2.49** (≥ 2.0 required) | leaves room to climb and to steer at full vane deflection |
| Hover speed | 2330 rad/s (22,300 rpm), 64 % of max | ω = √(W / k) |
| Exhaust speed at hover | 24 m/s | momentum theory, v = √(T / ρA) |
| Hover power | ≈ 240 W electrical | ideal 114 W, figure of merit 0.55, motor+ESC 85 % |
| Hover current | ≈ 16 A (8 A per motor) | well inside the 35 A ESC |
| Hover time | ≈ 4 min | 1500 mAh, using 80 % |

If you buy 2400 KV motors instead of 2600 KV, max speed drops ~7 % and
thrust-to-weight to about 2.15 — still above the 2.0 minimum.

### Steering authority

| Quantity | Value |
|---|---:|
| Vane lift per radian at hover thrust | 2.18 N/rad (0.38 N at the 10° control limit) |
| Roll/pitch arm (COM to hinge line) | 130 mm |
| Max roll/pitch acceleration | 8.7 rad/s² |
| Max yaw acceleration | 17.5 rad/s² |
| Vane hinge moment at full thrust, 10° | 0.03 kg·cm (servo: 1.6 kg·cm → 50× margin) |
| Servo time for 10° | 17 ms (ES08MD II, 6 V) |

The hinge sits at the quarter chord, where a thin symmetric airfoil's lift
acts, so the servos barely work. The real limit on response is servo speed,
which is why the controller uses only ±10° of the ±25° the mechanism allows.

### Clearances (`checks.py`)

| Check | Value | Requirement |
|---|---:|---|
| Prop tip gap per side | 2.0 mm | ≥ 1.5 mm (HARD) |
| Prop-to-prop spacing | 76 mm | ≥ 20 mm |
| Lower prop to vane leading edge | 12 mm | ≥ 10 mm |
| Vane tip to duct wall | 1.5 mm | > 0 |
| Vane trailing edge above the floor | 57 mm | ≥ 30 mm |
| Flow sensor above the floor | 90 mm | ≥ 80 mm (HARD) |
| Pod tail tip above the inlet lip | 23 mm | > 0 |
| Inlet curtain area / duct area | 2.1 | ≥ 1.5 |
| Interference between parts | none | at 0° and ±25° vane deflection |
| Tip-over angle on the legs | 26° | — |

## Design decisions

1. **Pod above the duct, not around it.** Keeps the inlet open and the battery
   (the biggest mass) on the axis, and it's the layout Adam had started.
   The cost is height (393 mm to the dome) and a slightly larger pitch inertia; the
   benefit is a 130 mm vane arm, 30 % more than the simulation first assumed.
2. **ESC between the motors.** A 20×20 4-in-1 ESC sits in a bay between the
   two motor plates: short phase wires, cooled by the prop wash, on the axis.
   Only two of its four channels are used.
3. **Bottom prop mounted flipped.** The lower motor hangs upside down, so its
   prop is mounted face-toward-the-motor to push air down. Use a CCW prop
   there and a CW prop on top (counter-rotating pair).
4. **Vanes cantilevered from the servos.** No hub in the middle of the jet;
   each vane's 12 mm root stub runs in a 13 mm port in the wall as a backup
   bearing, and the servo horn screws to its end (no spline adapter to print).
5. **Sensors on a leg.** Outside the jet, 90 mm above the floor (the flow
   sensor can't focus closer than 80 mm). The firmware tilt-corrects the
   range and rotates the flow axes by 45°.
6. **Tether eye through the dome.** Adam's apex hole now takes an M8 eye bolt
   that threads into the core plate, so tethered tests pull on the structure,
   not on the fairing; its nut also clamps the dome on.

## What to check when you build it (CONFIRM)

- Measure your exact motor (mount pattern, body height), servo (body, tab
  span, shaft offset), ESC and battery, and update `dims.py` if they differ;
  the rebuild re-runs every check.
- Weigh every printed part and the finished vehicle; put the real mass in
  `params/vehicle.yaml` and regenerate the gains.
- Check the prop tip gap all the way round with a feeler gauge before the
  first spin-up. Printed ducts can come out slightly oval.
