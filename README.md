# Monocopter

*A ducted, single-rotor drone that hovers like a tiny reusable rocket.*

> 📷 **Hero render coming soon** — CAD in progress.

## What it is

A drone with one ducted rotor instead of four. Air is pulled in through the top of
a duct and blown out the bottom, and four small fins (thrust vanes) in the exhaust
steer it — the same idea rockets use to land upright. This repository holds the
whole project: the CAD, the simulation used to design its controller, the flight
firmware, and the test results.

## How it flies

- **Lift:** two motors mounted back-to-back inside the duct spin in opposite
  directions, so their twisting forces cancel out.
- **Steering:** four servo-driven vanes deflect the exhaust. Tilting opposite
  vanes rolls or pitches the vehicle; tilting all four the same way spins it (yaw).
- **Sensing:** an IMU measures orientation, a laser rangefinder measures height,
  and an optical-flow camera measures drift over the floor.
- **Control:** an LQR controller, designed in the Python simulation, runs on a
  Teensy 4.1 at 200 Hz.

## Design

CAD is done in Onshape. *(Public Onshape link coming soon.)*
Design rules and dimensions: [`cad/DESIGN_CONSTRAINTS.md`](cad/DESIGN_CONSTRAINTS.md).

## Simulation

Before building, the vehicle was flown in a Python simulation that models its
physics, designs the controller (LQR), and generates the controller gains for
the flight firmware. **[Read the simulation write-up →](docs/simulation.md)**

![Altitude step in simulation](docs/images/sim/altitude_step.png)

## Build log

*(Coming soon.)*

## Status

| # | Phase | Status |
|---|---|---|
| 0 | Repo foundation | ✅ Done |
| 1 | Concept design + simulation v0 | 🟡 Simulation done, concept CAD in progress |
| 2 | Bench testing (thrust stand) | ⚪ Not started |
| 3 | Detailed CAD + build | ⚪ Not started |
| 4 | Firmware bring-up | ⚪ Not started |
| 5 | Gimbal-stand tuning | ⚪ Not started |
| 6 | Tethered → free hover | ⚪ Not started |
| 7 | Position hold | ⚪ Not started |
| 8 | Ground station | ⚪ Not started |

## Repository layout

```
cad/             CAD exports, renders, design constraints
params/          Vehicle and controller parameters (one source of truth)
sim/             Python simulation and controller design
firmware/        Flight firmware for the Teensy 4.1
tools/           Log and bench-test analysis
docs/            Design documents, plans, write-ups, images
```

## Credits

Inspired by Emil Jacobsen's master's thesis project
[SolidGeek/SingleRotorUAV](https://github.com/SolidGeek/SingleRotorUAV) (MIT license),
which showed this vehicle concept flying. This project is an independent design:
no CAD or code is copied from it.

## License

[MIT](LICENSE)
