# Monocopter — Design Document

*Status: draft for owner approval · 2026-12-09*

> **Update 2026-12-23:** the detailed airframe CAD (finishing the Onshape pod
> as a parametric model in `cad/`), wiring, parts list and flight firmware are
> now in the repo. See [`../mechanical-design.md`](../mechanical-design.md),
> [`../electronics.md`](../electronics.md) and [`../../firmware/`](../../firmware/).

## 1. Intent

Build a flying, ducted, single-rotor ("mono-copter") drone that hovers like a
small reusable rocket and steers by deflecting its exhaust with thrust vanes.
The project and its GitHub repository are a **portfolio piece for college
applications**, with the owner's **CAD and mechanical design** as the
centerpiece.

It is inspired by Emil Jacobsen's master's thesis project
[SolidGeek/SingleRotorUAV](https://github.com/SolidGeek/SingleRotorUAV)
(MIT license). That project is a reference for physics, layout and proven
part choices — not something to copy. This repo must read as original work and
credit the inspiration clearly.

**Division of work**

| Owner | Claude |
|---|---|
| All CAD (airframe, duct, vanes, mounts, test stands) | Python simulation and controller design |
| Physical build, wiring, printing | Flight firmware (C++) |
| Flight testing (with safety procedure) | Ground station software |
| Final say on design choices | Log analysis tools, repo structure, docs drafts |

## 2. Goals, non-goals, anti-goals

**Goals**
1. A vehicle that hovers stably, holds altitude, and (stretch) holds position indoors.
2. A Python simulation that models the vehicle well enough to design its
   controller before it flies.
3. Custom flight firmware whose controller gains come from that simulation.
4. A repo a college admissions reader can understand in two minutes: renders,
   design decisions, test results, flight video, at the top.
5. A ground station (live telemetry + commands) once the vehicle hovers.

**Non-goals (for v1)**
- Outdoor flight, GPS, waypoint missions.
- Custom PCBs (off-the-shelf boards and a wiring harness first; a custom power
  board is a possible later upgrade and portfolio piece).
- Matching the reference project's performance numbers.

**Anti-goals — failure even if it "works"**
- A repo that looks like a copy of SingleRotorUAV, or where the CAD is buried
  under code.
- Free flight before the controller has been proven on the gimbal test stand.
- Any setup where losing the radio/WiFi link means the motors can't be cut.

## 3. Constraints

- **Safety:** ducted props at high power can injure. Hard rules: RC transmitter
  kill switch on a dedicated channel that the firmware obeys above everything
  else; first runs on the gimbal stand, then tethered; never hold it by hand.
- **Mass target:** under 1 kg all-up (the reference landed at 0.97 kg; it was
  0.83 kg in CAD — wiring added ~140 g, so budget for it).
- **Thrust-to-weight:** at least 2:1 at full throttle for control margin.
- **No MATLAB.** Everything is Python (free).
- **Indoor operation:** optical flow needs a textured floor and decent light.
- **Budget:** owner's target is ~$250. The full parts list (including a
  transmitter and charger the owner doesn't have yet) is estimated at
  $350–400, so purchases are staged by phase and optional parts are deferred
  (see §5 "Budget"). The owner confirmed $250 can stretch somewhat; prefer
  the savings levers where they don't hurt performance or safety.
- **Printing:** owner has a Creality K1C (220 × 220 × 250 mm) and access to a
  larger printer. Parts must fit the K1C unless there's a strong reason;
  the duct for 5" props (~130 mm inside) fits comfortably.
- **CAD:** Onshape. The repo links to the public Onshape document and carries
  STEP/STL exports and renders; mass, center of mass and inertia come from
  Onshape's Mass Properties tool into `params/vehicle.yaml`.
- **Owner experience:** has soldered and has flown a drone; has not built one.
  Docs must include a wiring diagram, pinout, step-by-step bring-up checklist
  and LiPo safety notes.
- **Two computers:** the owner works on two machines with GitHub Desktop.
  Everything lives in GitHub (code, exports, docs) or Onshape (CAD), so
  nothing important stays on one machine.

## 4. Approaches considered

| | Approach | Trade-off |
|---|---|---|
| **A ✅** | **Custom firmware on a Teensy, controller designed in our Python sim, custom Python ground station** | Most original, strongest portfolio story; slowest to first hover and buggy code can crash the airframe — mitigated by the gimbal test stand. |
| B | ArduPilot ("CoaxCopter" frame) on an off-the-shelf flight controller, Mission Planner as ground station | Fastest and most reliable to fly; code side is mostly configuration, less distinctive. |
| C | ArduPilot first, then custom firmware | Lowest airframe risk; buys two flight controllers and does integration twice. |

**Chosen: A.** Time isn't a constraint and originality is the point. B remains
the fallback if custom firmware stalls.

## 5. Decisions made

### Vehicle layout (default — owner may change in CAD)
Same principle as the reference, owner's own design:
- Cylindrical duct, air drawn in at the top.
- **Two motors back-to-back, counter-rotating (coaxial)** so motor torque
  cancels; yaw comes from the vanes.
- **Four thrust vanes** at the exhaust, each on its own servo; vanes give roll,
  pitch and yaw.
- Electronics and battery stacked above the duct, keeping the center of mass
  on the central axis.

### Hardware (starting point, from the reference's proven parts)
| Function | Part | Notes |
|---|---|---|
| Flight computer | **Teensy 4.1** | 4.1 not 4.0: built-in microSD slot for logging |
| IMU | **BNO085** | Successor of the BNO080 (EOL); on-chip sensor fusion |
| Altitude | VL53L1X laser rangefinder | Down-facing |
| Horizontal drift | PMW3901 optical flow | Down-facing; needed for position hold only |
| Motors | 2× ~2600 KV 5" class quad motors | Reference: F40PRO 2600KV + 5045 tri-blade, ~1.2 kg thrust each on 4S |
| ESCs | 2× DShot ESCs with telemetry | RPM/voltage/current feedback |
| Servos | 4× fast metal-gear micro servos | Reference: DS213 (750°/s) |
| Battery | 4S LiPo ~2200 mAh, high C | |
| Pilot link | Hobby RC transmitter + receiver (SBUS/CRSF) | Throttle/altitude, mode, **kill switch** |
| Ground station link (phase 8) | ESP32 WiFi bridge on a Teensy UART | |

### Software
- **Simulation (`sim/`, Python):** nonlinear 6-DOF rigid-body model; motor as
  a first-order system; thrust ∝ ω²; vane forces from a thin-airfoil lift model
  in the prop wash. Linearize at hover, design LQR gains with integral action
  on altitude (attitude/altitude inner loop) and a position outer loop,
  matching the reference's controller structure. Verify in nonlinear sim with
  noise, delays and actuator limits. Export gains to a generated C header the
  firmware includes — gains are never hand-copied.
- **Vehicle parameters in one file** (`params/vehicle.yaml`): mass, center of
  mass, inertia (from CAD), thrust/motor constants (from bench tests), vane
  geometry. Both sim and firmware generation read it. This is the main
  hand-off between the owner's CAD and Claude's code.
- **Firmware (`firmware/`, C++, PlatformIO, Teensy 4.1):** fixed-rate loop
  (~200 Hz control); modules for sensors, estimator, controller, actuators
  (DShot + servos), RC input, safety/arming state machine, logging. Kill switch
  and failsafes (RC loss, tilt limit, low battery) are checked every loop.
  Logs in a binary format to SD, with a documented packet layout.
- **Tools (`tools/`, Python):** log decoder and plotting; bench-test analysis
  (thrust curve fit, motor time constant).
- **Ground station (`ground_station/`, Python, phase 8):** live plots, arm /
  takeoff / land / setpoint commands, recording. Uses the same packet format as
  the SD logs. The RC kill switch stays in charge.

### Budget (estimates, to be priced properly in the parts list)
| Stage | Items | Est. |
|---|---|---|
| Phases 1–2 (bench) | 2 motors, 2 ESCs, props, Teensy 4.1, 4S LiPo, charger, load cell + HX711 | ~$190 |
| Phases 3–6 (fly) | BNO085, VL53L1X, 4 servos, ELRS transmitter + receiver, wiring, filament | ~$160 |
| Phase 7 (stretch) | PMW3901 optical flow | ~$20 |
| Phase 8 | ESP32 | ~$8 |

Savings levers if $250 is a hard cap: cheaper servos, a 4-in-1 ESC, a used
or borrowed transmitter, skipping the optical-flow sensor.

### Test rigs (owner designs in CAD — portfolio pieces in their own right)
1. **Thrust stand:** motor pair + duct on a load cell to measure thrust vs
   throttle/RPM and the motor time constant → feeds the sim.
2. **Gimbal stand:** holds the vehicle at its center of mass so it can roll,
   pitch and yaw but not translate. Used to tune attitude control before
   free flight.

## 6. Phases

Each phase ends with something showable in the repo.

| # | Phase | Owner | Claude | Done when |
|---|---|---|---|---|
| 0 | Repo foundation | — | Structure, README skeleton, credits, license, sim scaffold | Repo is public-ready |
| 1 | Concept design + sim v0 | Concept CAD, mass budget | Sim from estimated params; sizing checks (thrust margin, vane authority) | Sim hovers in software with estimated params |
| 2 | Bench testing | Thrust stand CAD + build | Thrust stand firmware + analysis | Measured thrust curve and motor time constant in `params/` |
| 3 | Detailed CAD + build | Full airframe | Wiring diagram, pinout, parts list | Vehicle assembled; mass/inertia from CAD in `params/` |
| 4 | Firmware bring-up | Wiring, tests | Sensors, actuators, RC, kill switch, logging | Each subsystem verified on the bench, props off |
| 5 | Gimbal tuning | Gimbal stand CAD + build | Attitude controller, log analysis, sim-vs-real comparison | Stable attitude hold on the stand |
| 6 | Tethered → free hover | Flight tests | Altitude control | Stable hover with altitude hold |
| 7 | Position hold (stretch) | Flight tests | Optical-flow estimator, position loop | Holds position indoors |
| 8 | Ground station | ESP32 wiring | Ground station app + firmware link | Live telemetry and commands working |

## 7. Repository layout

```
README.md           Portfolio front page: hero render, video, story, results
docs/               Design docs, build log, test reports, images
cad/                Exports (STEP/STL), renders, link to live CAD document
params/             vehicle.yaml and bench-test data
sim/                Python model, controller design, gain export
firmware/           PlatformIO project for Teensy 4.1
tools/              Log decoding, plotting, bench analysis
ground_station/     Phase 8
```

## 8. Left to the builder

Library choices, test strategy, code structure inside each folder, log packet
layout, plotting style, CI setup.

## 9. Open questions for the owner

None at this time.
