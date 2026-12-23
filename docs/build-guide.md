# Build guide

From a pile of parts to a first tethered hover. Do the steps in order; each
one tests something before the next step depends on it.

> **Safety rules (every session):** props **off** for every bench test.
> Kill switch tested before props go on. Never hold the vehicle in your hand
> while armed. First spins on the gimbal stand, then tethered. Charge LiPos on
> a fire-safe surface, never unattended, and never use a puffy pack.

## 1. Print

PETG, 0.4 mm nozzle, 0.2 mm layers unless noted. Files: [`cad/stl/`](../cad/stl/).

| Part | Qty | Orientation | Settings |
|---|---:|---|---|
| duct | 1 | upright, lip up | 4 walls, 20 % gyroid; tree supports under the servo cradles only |
| motor_hub | 1 | upright | 5 walls, 40 %; supports under the upper plate |
| vane | 4 | standing on the inner tip | 100 % infill, 0.12 mm layers for a smooth airfoil |
| leg_with_sensor_bracket, leg | 1 + 3 | on their side | 5 walls, 30 % |
| pylon | 4 | on their side | 4 walls, 30 % |
| pod_shell | 1 | upright | 3 walls |
| pod_dome, pod_bowl | 1 + 1 | upside down on the rim | 2 walls (0.9 mm), or vase-mode-like; LW-PLA saves ~15 g |
| core_plate | 1 | plate on the bed | 4 walls, 30 % |
| avionics_box | 1 | upright | 3 walls |

After printing: melt in M3 heat-set inserts at every strut, leg and pylon
boss, the pod-shell bosses, and an M8 insert in the core-plate tether boss.

## 2. Weigh and measure (feeds the simulation)

1. Weigh each printed part and compare with [`cad/mass_properties.md`](../cad/mass_properties.md).
2. Measure the motor, servo, ESC and battery with calipers; if they differ
   from [`cad/src/dims.py`](../cad/src/dims.py), update it and run
   `cd cad && python src/build.py` (it re-runs every fit check).
3. Measure the duct bore in three directions: it must be 131 ± 0.5 mm.

## 3. Assemble the propulsion

1. Solder motor phase wires to ESC pads M1 (upper) and M2 (lower); solder the
   battery leads and the signal harness (2 × DShot + GND). Cover with heat-shrink.
2. Mount the ESC on M2 nylon standoffs on the lower hub plate.
3. Screw the upper motor on top of the hub and the lower motor underneath
   (M3 screws from inside the ESC bay; use thread-lock, not on the plastic).
4. Slide the hub into the duct and screw the four struts through the wall.
   Run the harness along the groove on the leg-1 strut and out of the slot.
5. **Props:** CW prop on the upper motor, normal way up. CCW prop on the lower
   motor, mounted **face toward the motor** (flipped), so both push air down.
   Spin each by hand: 2 mm gap all round, nothing touches.

## 4. Vanes and servos

1. Power a servo from a tester or the Teensy bench command at 1500 µs, fit the
   single-arm horn **parallel to the duct axis**, and screw the servo into its
   cradle.
2. Push the vane stub through the wall port from inside and screw the horn to
   the stub with 2 × M2.
3. Repeat for all four; vane 1 is on the body +x axis (mark it "FRONT").

## 5. Pod, pylons and legs

1. Wire the avionics box: Teensy, receiver and UBEC (see [`electronics.md`](electronics.md)).
2. Mount the BNO085 under the battery cage, chip facing **down**, its x arrow
   toward vane 1 (the firmware's `IMU_TO_BODY` assumes this).
3. Screw the core plate onto the shell ledge, thread the M8 eye bolt down
   through the dome hole into the core plate (it clamps the dome).
4. Bolt the pylons to the shell and to the duct lip; route the battery + lead
   down pylon 1, − down pylon 3, servo and sensor harnesses down pylons 2 and 4.
5. Screw on the legs; leg 1 (with the sensor bracket) goes on the 45° diagonal
   between vanes 1 and 2. VL53L1X and PMW3901 face straight down.
6. Battery in the cage from below, velcro strap through the rails, tail
   fairing on with the three thumb screws.
7. **Check the balance:** hang the vehicle from the tether eye. It should hang
   straight; if not, move the receiver/UBEC inside the box until it does.

## 6. Bring-up checklist (props OFF)

Flash the firmware (`pio run -d firmware -e teensy41 -t upload`) and open the
serial monitor. Tick each line before going on.

- [ ] Start-up line shows `imu ok, range ok, flow ok, log LOG000xx.BIN`.
- [ ] Tilt the vehicle by hand and watch the status line. Body x points at
      vane 1, y at vane 2, z up. Lowering the vane-4 side (−y down) must read
      **positive roll**; lowering the vane-1 side (+x down) must read
      **positive pitch**; turning it counter-clockwise seen from above must
      increase **yaw**. If not, fix `IMU_TO_BODY` in `config.h`.
- [ ] `sensors`: the range reads ~0.088 m on the legs and grows as you lift it.
- [ ] Radio: `rc:ok`, link quality ~100 %; each stick and switch moves the
      right channel.
- [ ] Battery voltage on the status line matches a multimeter within 0.1 V
      (otherwise fix `VBAT_DIVIDER`).
- [ ] `vane 1 10` … `vane 4 10`: each vane swings its trailing edge
      **clockwise seen from above**. That throws the air clockwise, so the
      vane pushes the vehicle counter-clockwise, which is the + direction in
      the simulation. If one goes the wrong way, flip
      its `direction` in `SERVO_CAL`. Adjust `center_us` until each vane is
      straight at `center`.
- [ ] Arm with throttle up: refused. Arm with the vehicle tilted 20°: refused.
- [ ] Arm normally in ATTITUDE mode, throttle low: motors spin at idle (no
      props!). Flip the **kill switch**: they stop at once. Release kill: they
      stay stopped until you cycle the arm switch.
- [ ] Turn the radio off while armed: motors stop within 0.3 s.
- [ ] Tilt the vehicle past 35° while armed: motors stop.
- [ ] After the session, the SD card has a log; `python tools/decode_log.py
      LOG000xx.BIN` prints a summary and writes a plot.

## 7. Thrust stand (phase 2)

Bolt the duct + hub (no pod) to the load cell with at least one prop diameter
of free air below it. Step the throttle in ATTITUDE mode and log thrust and
speed; fit `thrust_coeff_n_per_rad_s2`, `omega_max_rad_s` and
`time_constant_s` into `params/vehicle.yaml`, set `omega_per_volt` in
`firmware/include/config.h`, then `python -m monocopter_sim design`.

## 8. Gimbal stand, tether, free hover (phases 5–6)

1. **Gimbal stand, ATTITUDE mode:** vehicle pivots about its centre of mass
   (210 mm above the feet). Raise the throttle slowly. It should hold level and
   resist a push. Decode the log and compare with the simulation.
2. **Tethered, ALT_HOLD:** a light line from the eye bolt to the ceiling with
   ~30 cm of slack. Push the throttle stick above centre: it climbs to the
   height you hold it at; centre the stick and it holds.
3. **Free hover** only after several clean tethered flights, in a large room,
   over a textured floor, with a spotter on the kill switch.
