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
| Pod (z = 214–391 mm, tether eye on top) | tether eye, avionics box (Teensy 4.1, receiver, 5 V BEC), core plate, battery hanging upright in a 4-rail cage under the plate, BNO085 IMU under the plate on the axis | Heavy, compact, symmetric: keeps the centre of mass on the axis. The dome lifts off (unscrew the eye bolt) for USB and microSD access; the tail cone comes off (3 thumb screws) to change the battery |
| Inlet gap (z = 199–267 mm) | four pylons | Air enters sideways through the 68 mm gap: its "curtain" area is 2.1× the duct area, so the inlet speed stays low. The pod's tail cone points into the duct like a spinner and guides the flow |
| Duct (z = 55–199 mm) | 131 mm bore, rounded 12 mm inlet lip, two 5" props 76 mm apart, motor hub with the ESC between the motors | The duct recovers the tip losses of an open prop; counter-rotating props cancel each other's torque |
| Vanes (z = 57–87 mm) | four NACA 0012 vanes, hinged at quarter chord, each on its own servo outside the wall | Deflecting the exhaust makes side forces below the centre of mass → roll, pitch and (all four together) yaw |
| Legs (z = 0–127 mm) | four swept legs with round feet, between the vanes; a bracket bolted to leg 1 carries the rangefinder and optical-flow sensor | Footprint 290 mm across; sensors look straight down from outside the jet |

![Section view](../cad/renders/section.png)

## Parts

| Part | Qty | Material | Mass each | Notes |
|---|---:|---|---:|---|
| `duct` | 1 | PETG | 196 g | upright, no supports; 1.6 mm wall + 3 hoop rings; servo cradles, leg pads and pylon fins printed in |
| `motor_hub` | 1 | PETG (CF-PETG if you have it) | 21 g | lower motor plate (16×16 M3), four pillars, four streamlined struts with M3 inserts |
| `motor_hub_top` | 1 | PETG | 6 g | upper motor plate; screws onto the pillars (4 × M2.5) after the ESC is in |
| `vane` | 4 | PETG, 100 % infill | 6 g | NACA 0012, 30 mm chord × 54 mm span; Ø16 root stub turns in a Ø17 wall port, servo horn screws to its end (2 × M2 from inside the duct) |
| `leg` | 4 | PETG | 13 g | prints flat on its side; 2 M3 inserts, screws from inside the duct |
| `sensor_bracket` | 1 | PETG | 4 g | bolts to leg 1 (2 × M3); holds the VL53L1X and PMW3901 |
| `pylon` | 4 | PETG | 9 g | flat bar, prints on its side; one M3 bolt + nyloc nut to the duct fin, one to the pod-shell ear |
| `pod_shell` | 1 | PETG | 60 g | the structural ring (1.2 mm wall): carries the core plate, the pylons, the dome and the tail |
| `pod_dome`, `pod_bowl` | 1 + 1 | PETG or LW-PLA | 26 g, 27 g | fairings (0.9 mm walls); 6 cooling holes near the tail tip |
| `core_plate` | 1 | PETG | 33 g | plate + open-bottom battery cage with strap slots, one print (upside down) |
| `avionics_box` | 1 | PETG | 19 g | USB and microSD windows; centre column with an M5 insert for the tether eye |

STEP files for every part and the full coloured assembly are in
[`cad/step/`](../cad/step/) (import the assembly into Onshape to keep working
there); print-ready STL files are in [`cad/stl/`](../cad/stl/).

## Engineering checks

All numbers below are recomputed by the code: the clearances by
[`cad/src/checks.py`](../cad/src/checks.py) (also run on every push), the
vehicle numbers by `python -m monocopter_sim report`.

### Mass and balance

From the CAD model: **989 g all-up** = 506 g printed + 354 g bought parts +
128 g allowance for wires, connectors, screws and inserts (the reference
build gained ~140 g of wiring between CAD and reality, so the allowance is
deliberately generous). Full table: [`cad/mass_properties.md`](../cad/mass_properties.md).

- **Centre of mass:** 1.1 mm off the axis (limit ±2 mm), 209 mm above the floor.
  The battery leads run down opposite pylons (+ on pylon 1, − on pylon 3) and
  the signal harnesses down the other two, so even the wiring is symmetric.
- **Inertia about the COM:** Ixx = Iyy = 0.0116 kg·m², Izz = 0.0032 kg·m².
  Cross terms are under 1 % of these, so the simulation's diagonal-inertia
  assumption holds.
- **Weight savings made:** duct wall 2.0 → 1.6 mm with hoop rings (−28 g),
  fairing walls 1.2 → 0.9 mm (−17 g), leg mounting bosses instead of full-height
  pads (−18 g), lightened core plate (−10 g).

### Thrust

| Quantity | Value | How |
|---|---:|---|
| Weight | 9.70 N | 0.989 kg × 9.81 |
| Max thrust (both motors) | 23.5 N | k·ω²max, ESTIMATE until the thrust stand |
| Thrust-to-weight | **2.42** on a full pack (≥ 2.0 required) | about 2.1 at 3.9 V per cell and 1.9 at 3.7 V, because top speed falls with voltage |
| Hover speed | 2355 rad/s (22,500 rpm), 64 % of max | ω = √(W / k) |
| Exhaust speed at hover | 24 m/s | momentum theory, v = √(T / ρA) |
| Hover power | ≈ 250 W electrical | ideal 119 W, figure of merit 0.55, motor+ESC 85 % |
| Hover current | ≈ 17 A (8.5 A per motor) | well inside the 35 A ESC; full throttle is near 35 A per motor, so measure it on the thrust stand |
| Hover time | ≈ 4 min | 1500 mAh, using 80 % |

These thrust numbers are estimates for 2207 2400 KV motors. If yours are
2600 KV, top speed and thrust go up about 8 % and 17 %, and so does the current
(check the ESC limit on the thrust stand). The thrust stand (build guide,
step 7) replaces all of them with measured values.

### Steering authority

| Quantity | Value |
|---|---:|
| Vane lift per radian at hover thrust | 2.03 N/rad (0.35 N at the 10° control limit) |
| Roll/pitch arm (COM to hinge line) | 130 mm |
| Max roll/pitch acceleration | 8.0 rad/s² |
| Max yaw acceleration | 16.6 rad/s² |
| Vane hinge moment at full thrust, 10° | 0.03 kg·cm (servo: 1.6 kg·cm → 50× margin) |
| Servo time for 10° | 20 ms (ES08MD II at 5 V) |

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
| Pod tail tip above the inlet lip | 15 mm | > 0 |
| Inlet curtain area / duct area | 2.1 | ≥ 1.5 |
| Interference between parts | none | at 0°, ±25° and alternating ±25° vane deflection |
| Overhangs that need support | none | `printcheck.py`, every part in its print orientation |
| Tip-over angle on the legs | 26° | — |

## Design decisions

1. **Pod above the duct, not around it.** Keeps the inlet open and the battery
   (the biggest mass) on the axis, and it's the layout Adam had started.
   The cost is height (393 mm to the dome) and a slightly larger pitch inertia; the
   benefit is a 130 mm vane arm, 30 % more than the simulation first assumed.
2. **ESC between the motors.** A 20×20-mount 4-in-1 ESC (about 35 mm square)
   sits between the two motor plates: short phase wires, cooled by the prop
   wash, on the axis. The upper plate is a separate part so the board can go
   in. Only two of its four channels are used.
3. **Bottom prop mounted flipped.** The lower motor hangs upside down, so its
   prop is mounted face-toward-the-motor to push air down. Use a CCW prop
   there and a CW prop on top (counter-rotating pair).
4. **Vanes cantilevered from the servos.** No hub in the middle of the jet;
   each vane's 16 mm root stub runs in a 17 mm port in the wall as a backup
   bearing, and the servo horn screws to its end with two M2 screws driven
   from inside the duct (no spline adapter to print). The inner tips stop
   10 mm from the axis, so opposite vanes can't touch at full deflection.
5. **Sensors on a leg.** Outside the jet, 90 mm above the floor (the flow
   sensor can't focus closer than 80 mm). The firmware corrects the range for
   tilt and for the sensor's offset from the centre of mass, and rotates the
   flow axes by 45°.
6. **Tether eye through the dome.** Adam's apex hole takes an M5 eye bolt
   that threads into an insert in the avionics box's centre column, so
   tethered tests pull on the structure, not on the fairing, and the bolt also
   clamps the dome on. (An M8 eye bolt would weigh about 45 g, more than the
   dome.)
7. **Printable shapes.** To print without supports, the dome rises as a 35°
   cone from a rounded shoulder to a small flat top, and the tail is a
   straight cone. The ribs, ledges and bosses all have 45° undersides.
8. **Battery strapped in from below.** The cage has an open bottom, so the
   battery slides out once the tail cone is off; a 20 mm strap through the
   plate holds it, and stop tabs keep it off the IMU.

## What to check when you build it (CONFIRM)

- Measure your exact motor (mount pattern, body height), servo (body, tab
  span, shaft offset, horn hole spacing), ESC, IMU board holes, sensor board
  holes and battery, and update `dims.py` if they differ;
  the rebuild re-runs every check.
- Weigh every printed part and the finished vehicle; put the real mass in
  `params/vehicle.yaml` and regenerate the gains.
- Check the prop tip gap all the way round with a feeler gauge before the
  first spin-up. Printed ducts can come out slightly oval.
