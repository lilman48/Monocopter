# Simulation v0

Before building anything that spins at 20,000 rpm, I wanted to know whether the
design *can* be controlled, and to have a controller ready to try. So the
vehicle was first flown in software.

## What the model includes

The simulation (`sim/`, Python) treats the monocopter as a rigid body that can
move and rotate freely in 3D (6 degrees of freedom):

- **Thrust** from the two counter-rotating motors grows with the square of
  motor speed. The motors don't respond instantly: they take about 35 ms to
  reach a new speed.
- **Vane forces:** each vane works like a small wing sitting in the exhaust jet.
  The faster the jet (more thrust), the more force a vane makes for the same
  angle. Because the vanes sit below the center of mass, their sideways forces
  tip the vehicle (roll and pitch); because they sit off-center, tilting all
  four the same way spins it (yaw).
- **Gravity, inertia, and the coupling between rotations** (Euler's equations).
- **Sensor noise and delay** can be switched on to check the controller isn't
  fragile.

**Left out for now:** drag of the vanes and body, ground effect near the floor,
battery voltage sagging during a flight, and flexing of printed parts. These are
measured or added later once there's hardware to compare against.

## One file of numbers

Every physical number lives in [`params/vehicle.yaml`](../params/vehicle.yaml):
mass, inertia, motor constants, duct and vane geometry. Mass, inertia and the
duct and vane geometry now come from the finished CAD model (marked `CAD`, see
[`cad/mass_properties.md`](../cad/mass_properties.md)). The motor constants are
still **estimates** (marked `ESTIMATE`) until the thrust stand measures them;
then everything below is regenerated with one command.

## Sizing check

```
python -m monocopter_sim report
```

| Check | Value | Meaning |
|---|---|---|
| Thrust-to-weight | 2.42 (min 2.0) ✅ | Full throttle on a full pack lifts 2.4× the vehicle's weight, margin for climbing and control (about 1.9× near the end of a flight, as the pack voltage drops) |
| Max roll/pitch acceleration | 8.0 rad/s² | How hard the vanes can tip the vehicle at hover |
| Max yaw acceleration | 16.6 rad/s² | How hard the vanes can spin it |

## Designing the controller (LQR)

The controller has two layers, like the reference project:

1. **Hover loop** — keeps the vehicle level, pointed the right way, and at the
   right height. It reads orientation, rotation rates and height, and directly
   commands the four vane angles and motor speed.
2. **Position loop** — to move sideways, the vehicle has to lean. This loop
   turns "I'm 0.5 m from where I should be" into "lean 5° forward".

Both are designed with **LQR (linear-quadratic regulator)**. Instead of hand-
tuning dozens of gains, you state how far each quantity is allowed to stray
(e.g. "roll within 0.05 rad", "vanes within 10°") in
[`params/controller.yaml`](../params/controller.yaml), and LQR computes the best
trade-off between accuracy and actuator effort. The resulting gains are written
straight into [`firmware/include/gains_generated.h`](../firmware/include/gains_generated.h)
for the flight computer, so they are never copied by hand.

```
python -m monocopter_sim design
```

## Results (CAD mass properties, estimated motor constants)

**Climbing to 0.5 m.** The motor briefly hits full speed, then settles. It
overshoots by about 5 cm and creeps back as the integral term removes the error.

![Altitude step](images/sim/altitude_step.png)

**Recovering from being knocked 10° sideways.** Level again in about 1.5 s,
drifting only ~10 cm, with the vanes reaching their 10° limit only for an instant.

![Attitude recovery](images/sim/attitude_recovery.png)

**Moving 0.5 m sideways.** The vehicle leans about 6° to accelerate, then
leans back to stop. It overshoots by ~15 cm — the position loop is tuned
gently for now and will be tightened once real flight data exists.

![Position step](images/sim/position_step.png)

## Testing

The simulation has an automated test suite (`pytest sim/tests`) that runs on
every push to GitHub. It checks the physics (e.g. at hover thrust the vehicle
neither rises nor falls; a vane pair produces pure roll), the controller
(stability, limits, angle wrap-around), and whole simulated flights.

**Software in the loop.** `test_firmware_parity.py` compiles the flight
firmware's C++ controller, feeds it the same states as the Python controller
along a 6-second flight (including a yaw command across the ±180° seam), and
checks that every output agrees to within 0.1 % of the actuator's range. It
then flies the nonlinear simulation with the C++ controller in the loop. So
the code that will fly is the code that was simulated.

## Next steps

1. ~~Replace the estimates with real mass and inertia from the CAD model.~~ Done.
2. Measure the motors' thrust curve and response time on the thrust stand.
3. Re-run `design`, and compare the simulation against the real vehicle on the
   gimbal stand.
