# CAD Design Constraints

The numbers the airframe must respect. Each one is tagged:

- **HARD** — set by physics or a part; don't change without telling the sim side.
- **TARGET** — the value the simulation currently assumes; you may change it,
  but then update `params/vehicle.yaml` so the sim stays truthful.
- **CONFIRM** — depends on the exact part bought; get the real number from the
  vendor's drawing/STEP file or measure it with calipers.

Use the reference project (SolidGeek/SingleRotorUAV) for ideas about *how* to
solve a problem, not for dimensions — this design should be your own.

**Status (Dec 2026):** the full airframe is modelled in [`src/dims.py`](src/dims.py)
and checked against every HARD and TARGET row here by `src/checks.py` (run in CI).
See [`../docs/mechanical-design.md`](../docs/mechanical-design.md) for how each
constraint was met.

## 1. Overall

| Item | Value | Tag | Why |
|---|---|---|---|
| All-up mass | < 1000 g, aim ≤ 900 g in CAD | TARGET | Reference was 830 g in CAD, 968 g real — wiring adds ~140 g |
| Largest printed part | fits 220 × 220 × 250 mm | HARD | Creality K1C build volume (larger printer only if necessary) |
| Center of mass | on the motor axis, within ±2 mm sideways | HARD | Off-axis COM = constant tilt the vanes must fight |
| Mass symmetry | heavy parts mirrored around the axis | HARD | Keeps the inertia matrix diagonal (the sim assumes this) |

## 2. Duct and propellers

| Item | Value | Tag | Why |
|---|---|---|---|
| Propeller | 5" (127 mm) diameter, tri-blade, e.g. 5045 | TARGET | Matches ~2600 KV motors on 4S |
| Duct inner diameter | 131 mm (≈ 2 mm tip gap per side) | TARGET | Small gap = more thrust; printed parts need some clearance |
| Tip gap | ≥ 1.5 mm per side, at the flexiest point | HARD | Props flex; a strike shatters a blade |
| Duct wall | 1.6 mm + 3 outer hoop rings (was ≥ 2 mm) | TARGET | Rings keep the bore round; saves ~28 g. Check the tip gap all round after printing |
| Inlet lip | rounded (radius ≈ 8–12 mm) | TARGET | A sharp inlet loses thrust in a duct |
| Prop-to-prop spacing (coaxial) | ≥ 20 mm between prop planes | TARGET | Too close = noise and lost efficiency |

## 3. Motors (coaxial, back-to-back)

| Item | Value | Tag | Why |
|---|---|---|---|
| Motor class | 22xx/23xx, ~2600 KV | TARGET | Reference used F40PRO 2600 KV |
| Mounting pattern | 16 × 16 mm, M3 (typical for this class) | CONFIRM | Check the motor you buy |
| Motor body | ~28 mm diameter × ~32 mm tall | CONFIRM | |
| Spin directions | top and bottom motors opposite | HARD | Cancels motor torque; props must be the matching CW/CCW versions |
| Mount stiffness | no flex or resonance; supported by ≥ 3 arms/struts | HARD | Vibration ruins IMU readings |
| Struts in the airflow | thin, airfoil-shaped if possible | TARGET | They block thrust |

## 4. Thrust vanes and servos

**Numbering (HARD, the firmware and sim depend on it):** looking down from the
top, vane 1 is on the body +x axis, then 2, 3, 4 counter-clockwise at 90°
steps. Body +x is the "front" of the vehicle — mark it on the part.

| Item | Value | Tag | Why |
|---|---|---|---|
| Vane count | 4, in the exhaust below the props | HARD | Needed for roll, pitch and yaw |
| Hinge axis | radial (points at the motor axis) | HARD | Matches the force model |
| Vane area | ≈ 1800 mm² each (e.g. 30 mm chord × 60 mm span) | TARGET | Sim value; more area = more authority, more drag |
| Vane center distance from axis | ≈ 35 mm | TARGET | Sets yaw authority |
| Vane hinge distance below COM | ≈ 100 mm | TARGET | Longer arm = more roll/pitch authority |
| Airfoil | symmetric (e.g. NACA 0012), hinge at ~25 % chord | TARGET | Symmetric = no lift at 0°; 25 % chord = low servo load |
| Vane travel | ±10° used by control, ±25° mechanical clearance | HARD | Linear lift region; room for calibration |
| Leading edge to lower prop | ≥ 10 mm | TARGET | Smoother flow onto the vanes |
| Servos | fast metal-gear micro servos | CONFIRM | Get the exact body size from the one you buy |
| Servo-to-vane link | direct on the shaft, no slop | HARD | Backlash = wobble the controller can't fix |

## 5. Electronics bay

| Item | Value | Tag | Why |
|---|---|---|---|
| IMU (BNO085) | on the motor axis, as close to the COM as possible | HARD | Off-center IMU sees false accelerations. As built: on the axis under the core plate, 125 mm above the COM (the COM is in the open inlet gap, where nothing can be mounted). The firmware uses its acceleration only for height, where the error from rotation is under 0.05 m/s² at hover rates |
| IMU orientation | its axes aligned with body x/y/z (x toward vane 1) | HARD | Or tell the firmware the rotation |
| IMU mounting | soft-mounted (foam/grommets), away from motors | TARGET | Vibration isolation. As built: M2.5 nylon standoffs with a rubber washer under each (CONFIRM board hole spacing) |
| Teensy 4.1 | 61 × 18 mm; **no mounting holes** — design a clip/cradle | CONFIRM | |
| microSD slot | reachable without disassembly | TARGET | You'll pull logs after every flight |
| USB port | reachable without disassembly | TARGET | Firmware updates |
| Battery | 4S LiPo 1500 mAh, ≤ 36 × 36 × 76 mm (hangs upright in the open-bottom cage, held by a 20 mm strap) | CONFIRM | Removable without tools: 3 thumb screws hold the tail fairing |
| Battery position | centered on the axis | HARD | Biggest single mass |
| Antenna (RC receiver) | outside the carbon/metal parts, away from ESC wires | TARGET | Link reliability |
| ESP32 (phase 8) | reserve ~25 × 20 mm space | TARGET | Ground station link later |

## 6. Down-facing sensors and legs

| Item | Value | Tag | Why |
|---|---|---|---|
| Laser rangefinder (VL53L1X) | clear downward view; ≥ 40 mm above floor when landed | HARD | Minimum range ≈ 4 cm |
| Optical flow (PMW3901) | clear downward view; ≥ 80 mm above floor when landed if possible | HARD | It can't focus closer than ~80 mm |
| Sensor view | not blocked by legs, vanes, or exhaust turbulence | HARD | |
| Landing legs | vanes ≥ 30 mm above floor at full deflection | TARGET | Protects vanes |
| Leg footprint | wider than the duct, or ≥ 1.5 × COM height | TARGET | Doesn't tip over on landing |
| Tether point | strong point on top, on the axis | HARD | For tethered tests (phase 6) |

## 7. Gimbal stand (phase 5) and thrust stand (phase 2)

- Gimbal pivot must pass through the vehicle's COM (adjustable ±20 mm),
  free in roll, pitch and yaw. (HARD)
- Thrust stand: duct + motors mounted on a load cell; the airflow must have
  ≥ 1 prop diameter of free space below it, or the floor reflects air back and
  skews the measurement. (HARD)

## Hand-off back to the sim

When the CAD changes, open Onshape **Mass properties** on the full assembly and
copy into `params/vehicle.yaml`:
mass, center of mass, inertia (xx, yy, zz) about the COM, vane area, vane
distances (radius from axis, distance below COM), duct inner diameter.
