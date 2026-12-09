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
mass, inertia, motor constants, duct and vane geometry. Right now most of them
are **estimates** (marked `ESTIMATE`) based on the reference project and rough
calculations. As the CAD matures and the thrust stand produces measurements,
these get replaced with real values and everything below is regenerated with
one command.

## Sizing check

```
python -m monocopter_sim report
```

| Check | Value | Meaning |
|---|---|---|
| Thrust-to-weight | 2.47 (min 2.0) ✅ | Full throttle lifts 2.5× the vehicle's weight — margin for climbing and control |
| Max roll/pitch acceleration | 8.8 rad/s² | How hard the vanes can tip the vehicle at hover |
| Max yaw acceleration | 13.8 rad/s² | How hard the vanes can spin it |

## Designing the controller (LQR)

The controller has two layers, like the reference project:

1. **Hover loop** — keeps the vehicle level, pointed the right way, and at the
   right height. It reads orientation, rotation rates and height, and directly
   commands the four vane angles and motor speed.
2. **Position loop** — to move sideways, the vehicle has to lean. This loop
   turns "I'm 0.5 m from where I should be" into "lean 5° forward".

Two safety limits sit on top: the motor is never commanded below 60 % of hover
speed in flight (the vanes need airflow to steer), and large height changes are
turned into a steady climb or descent instead of a sudden lurch.

Both loops are designed with **LQR (linear-quadratic regulator)**. Instead of hand-
tuning dozens of gains, you state how far each quantity is allowed to stray
(e.g. "roll within 0.05 rad", "vanes within 10°") in
[`params/controller.yaml`](../params/controller.yaml), and LQR computes the best
trade-off between accuracy and actuator effort. The resulting gains are written
straight into [`firmware/include/gains_generated.h`](../firmware/include/gains_generated.h)
for the flight computer, so they are never copied by hand.

```
python -m monocopter_sim design
```

## Results (with estimated parameters)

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

## Next steps

1. Replace the estimates with real mass and inertia from the Onshape model.
2. Measure the motors' thrust curve and response time on the thrust stand.
3. Re-run `design`, and compare the simulation against the real vehicle on the
   gimbal stand.
