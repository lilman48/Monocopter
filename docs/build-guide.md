# Build guide

From a pile of parts to a first tethered hover. Do the steps in order; each
one tests something before the next step depends on it.

> **Safety rules (every session):** props **off** for every bench test.
> Kill switch tested before props go on. Never hold the vehicle in your hand
> while armed. First spins on the gimbal stand, then tethered. Charge LiPos on
> a fire-safe surface, never unattended, and never use a puffy pack.

## 1. Print

PETG, 0.4 mm nozzle, 0.2 mm layers unless noted. Files: [`cad/stl/`](../cad/stl/)
(already turned to the orientation below). **No part needs supports:**
`python cad/src/printcheck.py` checks every part in this orientation. The
biggest part, the duct, is 170 mm across and 144 mm tall, so it fits a
180 mm bed.

| Part | Qty | Orientation | Settings |
|---|---:|---|---|
| duct | 1 | upright, lip up | 4 walls, 20 % gyroid; the servo cradles print with it |
| motor_hub | 1 | upright, plate on the bed | 5 walls, 40 % |
| motor_hub_top | 1 | flat | 5 walls, 40 % |
| vane | 4 | standing on its root stub | 100 % infill, 0.12 mm layers for a smooth airfoil |
| leg | 4 | flat on its side | 5 walls, 30 % |
| sensor_bracket | 1 | back plate on the bed | 4 walls, 40 % |
| pylon | 4 | flat on its side | 4 walls, 40 % |
| pod_shell | 1 | upright | 3 walls |
| pod_dome | 1 | upright, rim on the bed | 2 walls (0.9 mm); the small flat top bridges |
| pod_bowl | 1 | rim on the bed, tip up | 2 walls; LW-PLA saves ~15 g on the dome and bowl |
| core_plate | 1 | plate on the bed (upside down) | 4 walls, 30 % |
| avionics_box | 1 | upright | 3 walls, 100 % in the centre column |

After printing, melt in heat-set inserts:

- M3: the four strut pads (motor_hub), two per leg, the four core-plate bosses
  and the three tail bosses in pod_shell.
- M5: the avionics-box centre column (for the tether eye bolt).

## 2. Weigh and measure (feeds the simulation)

1. Weigh each printed part and compare with [`cad/mass_properties.md`](../cad/mass_properties.md).
2. Measure the motor, servo (tab span, horn hole spacing), ESC, IMU board
   holes and battery with calipers; if they differ from
   [`cad/src/dims.py`](../cad/src/dims.py), update it and run
   `cd cad && python src/build.py` (it re-runs every check).
3. Measure the duct bore in three directions: it must be 131 ± 0.5 mm.
4. The battery must fit 36 × 36 × 76 mm.

## 3. Assemble the propulsion

1. Solder motor phase wires to ESC pads M1 (upper) and M2 (lower); solder the
   battery leads and the signal harness (2 × DShot + GND). Cover with heat-shrink.
2. Screw the lower motor to the underside of the motor_hub plate with
   **M3 × 6** screws (longer ones reach the windings; thread-lock on the screws
   only).
3. Mount the ESC on M2 nylon standoffs on top of the lower plate, then screw
   motor_hub_top onto the four pillars (4 × M2.5 × 8) and the upper motor on
   top of it (M3 × 6).
4. Slide the hub into the duct from the bottom and screw the four struts
   through the wall (M3 × 8 into the strut inserts).
5. Run the battery + lead along the strut at 45°, the − lead along the one at
   225° and the DShot harness along the one at 135°; zip-tie each through its
   strut slot and out through the slot in the wall above it.
6. **Props:** CW prop on the upper motor, normal way up. CCW prop on the lower
   motor, mounted **face toward the motor** (flipped), so both push air down.
   Spin each by hand: 2 mm gap all round, nothing touches.

## 4. Vanes and servos

1. Trim each servo's double-arm horn to 8 mm each side. If its holes aren't
   11 mm apart, drill two 1.6 mm holes 5.5 mm either side of the centre.
2. Power a servo at 1500 µs (servo tester or the Teensy `center` command),
   fit the horn **parallel to the duct axis**, and screw the servo into its
   cradle (its own tab screws).
3. Push the vane stub through the wall port from inside, line the horn up with
   the keyway, and screw the horn to the stub with 2 × M2 × 8 driven from
   inside the duct, beside the blade.
4. Repeat for all four; vane 1 is on the body +x axis (mark it "FRONT").
   Move each vane to ±25° by hand: nothing should touch.

## 5. Pod, pylons and legs

1. Wire the avionics box: Teensy, receiver and UBEC (see [`electronics.md`](electronics.md)).
   Screw the box to the core plate (2 × M3 × 10).
2. Mount the BNO085 under the core plate on the axis, on 3 mm M2.5 nylon
   standoffs with a rubber washer under each, chip facing **down**, its x
   arrow toward vane 1 (the firmware's `IMU_TO_BODY` assumes this).
3. Screw the core plate onto the shell ledge (4 × M3 × 10), set the dome on
   the shell, and thread the M5 eye bolt down through the dome hole into the
   box column. It clamps the dome; snug, don't crank it.
4. Bolt each pylon to its duct fin and to its shell ear (M3 × 16 + nyloc nut
   at each end). Route the battery + lead down pylon 1, − down pylon 3, servo
   and sensor harnesses down pylons 2 and 4.
5. Screw on the legs from inside the bore (2 × M3 × 10 each). Bolt the sensor
   bracket to leg 1 (2 × M3 × 12), on the 45° diagonal between vanes 1 and 2,
   and screw the VL53L1X and PMW3901 to it (M2 × 6) facing straight down.
6. Battery into the cage from below, leads end up, against the stop tabs, a 20 mm
   strap through the two slots in the plate around it. Tail cone on with the
   three thumb screws.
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
- [ ] `sensors`: the range reads ~0.09 m on the legs and grows as you lift it
      (the status line's z reads about 0 on the legs: the firmware tracks the
      centre of mass).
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
- [ ] Receiver failsafe set to No Pulses (see electronics.md). Turn the
      radio off while armed: motors stop within 0.3 s.
- [ ] Armed in ALT_HOLD, flip the mode switch to ATTITUDE: it stays in
      ALT_HOLD (disarm first to change to ATTITUDE).
- [ ] Tilt the vehicle past 35° while armed: motors stop.
- [ ] After the session, the SD card has a log; `python tools/decode_log.py
      LOG000xx.BIN` prints a summary and writes a plot.

## 7. Thrust stand (phase 2)

Bolt the duct + hub (no pod) to the load cell with at least one prop diameter
of free air below it. Step the throttle in ATTITUDE mode and log thrust and
speed; fit `thrust_coeff_n_per_rad_s2`, `omega_max_rad_s` and
`time_constant_s` into `params/vehicle.yaml`, set `omega_per_volt` in
`firmware/include/config.h`, then `python -m monocopter_sim design`.

Also measure the current at full throttle with a clamp meter or a watt meter
on a full pack. The ESC is rated 35 A per motor; if one motor draws more than
about 32 A, lower `MAX_THROTTLE` in `config.h` until it doesn't, and check that
thrust-to-weight is still above 2.

## 8. Gimbal stand, tether, free hover (phases 5–6)

1. **Gimbal stand, ATTITUDE mode:** vehicle pivots about its centre of mass
   (209 mm above the feet). Raise the throttle slowly. It should hold level and
   resist a push. Decode the log and compare with the simulation.
2. **Tethered, ALT_HOLD:** a light line from the eye bolt to the ceiling with
   ~30 cm of slack. Push the throttle stick above centre: it climbs to the
   height you hold it at; centre the stick and it holds.
3. **Free hover** only after several clean tethered flights, in a large room,
   over a textured floor, with a spotter on the kill switch.
