# Firmware

Flight firmware for the Teensy 4.1 (PlatformIO, Arduino framework).

```
firmware/
  include/gains_generated.h   controller gains, written by the simulation (never edit)
  include/config.h            pins, rates, RC channels, calibration
  lib/core/                   everything that decides anything; plain C++, no Arduino
    controller   cascaded LQR controller (port of sim/.../controller.py)
    estimator    attitude, altitude (range + accel), position (optical flow)
    safety       arming, kill switch, failsafes (RC loss, tilt, IMU, battery)
    crsf         ExpressLRS/Crossfire receiver protocol
    dshot        DShot frame encoding
    actuators    vane angle -> servo pulse, motor speed -> throttle
    log_format   binary log record (read by tools/decode_log.py)
  src/                        Teensy hardware layer + main loop
  test_host/                  tests of lib/core that run on any PC
```

## Build and upload

```
pip install platformio
cd firmware
pio run -e teensy41              # compile
pio run -e teensy41 -t upload    # flash over USB
pio device monitor               # status line at 10 Hz
```

## Test without hardware

```
make -C firmware/test_host       # 96 checks of controller, estimator, safety, CRSF, DShot
pytest sim/tests                 # includes test_firmware_parity.py: the C++ controller
                                 # is compiled and checked against the Python one, then
                                 # flies the nonlinear simulation
```

## Flight modes (AUX2, 3-position)

| Switch | Mode | Sticks | Use |
|---|---|---|---|
| Low | ATTITUDE | throttle = motor speed, roll/pitch = lean angle, yaw = turn | gimbal stand tuning |
| Mid | ALT_HOLD | throttle centred = hold height, up/down = climb/descend; roll/pitch = lean | tethered and first free hovers |
| High | POS_HOLD | as ALT_HOLD, but roll/pitch move a position setpoint | phase 7 (optical flow) |

In ALT_HOLD and POS_HOLD the vehicle idles on the ground until you push the
throttle above centre; that raises the height setpoint and it lifts off.

Mode-switch rules (see `nextMode()` in `lib/core/src/modes.h`):

- While armed it never drops from ALT_HOLD or POS_HOLD back to ATTITUDE. In
  ATTITUDE the throttle stick sets motor speed directly, and with the stick
  centred (as it is when holding height) that would cut thrust in mid air.
  Disarm first.
- It only enters ALT_HOLD or POS_HOLD with a rangefinder reading from the last
  200 ms. With the switch in an altitude mode and no height reading, it stays
  in ATTITUDE (the status line shows ATT).

## Safety logic

- **Kill switch (AUX3)** stops the motors from any state. Releasing it does
  nothing until the arm switch is also turned off.
- **Arming (AUX1)** needs: the switch flipped off→on (not just left on at
  power-up), throttle low, the vehicle within 10° of level, a working IMU,
  a live radio link and > 3.6 V per cell.
- **Radio lost > 0.3 s** (no frames, or the receiver reports 0 % link
  quality): in an altitude mode above 0.3 m it descends at
  0.3 m/s and stops when landed (or after 8 s); otherwise motors stop.
- **Tilt > 35° or IMU silent > 50 ms:** motors stop (crash detection).
- **Battery < 3.3 V per cell for 2 s:** automatic landing in altitude modes.

## Bench commands (USB serial, disarmed only, props off)

```
vane 1 10      move vane 1 to +10 deg (calibration, direction check)
center         all vanes to 0 deg
sensors        which sensors answered at start-up, last range reading
```

## Status

Written and tested on a PC (host tests + software-in-the-loop). **Not yet run
on the real Teensy.** Bring it up one subsystem at a time with the checklist in
[`../docs/build-guide.md`](../docs/build-guide.md).
