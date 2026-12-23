# Electronics

![Wiring diagram](images/wiring.png)

*(Regenerate with `python tools/diagrams/wiring_diagram.py`.)*

## How power flows

- **Battery → ESC:** the 4S pack sits in the pod; its + and − leads run down
  two **opposite** pylons (1 and 3) to the 4-in-1 ESC in the motor hub, so the
  heavy wires don't pull the centre of mass sideways. Use 14 AWG.
- **Battery → 5 V UBEC (5 A):** powers the four servos and, through a
  Schottky diode, the Teensy's VIN. The diode lets you plug in USB with the
  battery connected without back-feeding the regulator.
- **Receiver from Teensy VIN** (after the diode), not straight from the UBEC.
  That way it also runs on USB alone, which you need for the bench checks.
  ExpressLRS receivers draw well under 0.1 A.
- **Teensy 3.3 V:** powers the BNO085, VL53L1X and PMW3901 boards (all three
  also accept 5 V on their VIN pins if you prefer).
- **All grounds are common.**

## Teensy 4.1 pinout

The same names are used in [`firmware/include/config.h`](../firmware/include/config.h).

| Pin | Signal | Goes to |
|---|---|---|
| 0 / 1 | Serial1 RX / TX | ExpressLRS receiver TX / RX (CRSF, 420 kbaud) |
| 2, 3, 4, 5 | PWM 200 Hz | servo 1, 2, 3, 4 signal (vane 1 on body +x, then counter-clockwise from above) |
| 22 | DShot600 | ESC M1 → **upper** motor (spins clockwise seen from above) |
| 23 | DShot600 | ESC M2 → **lower** motor (spins counter-clockwise seen from above) |
| 18 / 19 | Wire SDA / SCL | BNO085 (I²C address 0x4A) |
| 15 | GPIO | BNO085 RST |
| 17 / 16 | Wire1 SDA1 / SCL1 | VL53L1X (separate bus: its wire runs down to leg 1) |
| 10, 11, 12, 13 | SPI CS / MOSI / MISO / SCK | PMW3901 optical flow |
| 41 (A17) | analog in | battery divider: 10 kΩ from BAT+ to A17, 1.5 kΩ from A17 to GND |
| 33 | GPIO | optional active buzzer |
| VIN | 5 V in / out | from the UBEC through a 1N5817 diode; also feeds the receiver |
| SD slot | built-in | flight logs (`LOG00001.BIN`, …) |

Motor pins 22 and 23 are on the same fast GPIO port, which lets the firmware
send both DShot frames with one register write (~27 µs for the pair).

## Radio channels

| Channel | Control |
|---|---|
| 1–4 | roll, pitch, throttle, yaw (AETR) |
| 5 (AUX1) | arm switch, 2-position |
| 6 (AUX2) | flight mode, 3-position: ATTITUDE / ALT_HOLD / POS_HOLD |
| 7 (AUX3) | **kill switch**, 2-position (high = kill) |

Put the kill switch somewhere your finger can find without looking.

In the receiver's settings (ExpressLRS Lua script or web page), set
**failsafe to "No Pulses"**. With "Last Position" the receiver keeps sending
the last sticks after the link drops; the firmware also checks the link
quality, but No Pulses makes radio loss unmistakable.

## ESC set-up (once, with ESC Configurator, props off)

1. Flash/confirm BLHeli_S, Bluejay or AM32 firmware, protocol **DShot600**,
   turn bidirectional DShot **off** (the firmware doesn't read it yet).
2. Set motor directions: M1 (upper) clockwise seen from above, M2 (lower)
   counter-clockwise seen from above. The lower motor is upside down, so
   check by looking at it from above, not from its own end.
3. Leave M3/M4 unconnected.

## Current and power budget

| Load | Hover | Peak |
|---|---:|---:|
| Two motors (through the ESC) | ~17 A | up to ~70 A at full throttle (about 35 A per motor; ESC: 35 A per channel, 45 A burst) |
| Four servos (5 V) | ~0.5 A | ~3 A when all four move at once |
| Teensy + sensors + receiver | ~0.25 A | 0.3 A |

A 1500 mAh pack at 100C can supply 150 A, and hover is only ~11C, so the
battery is not the limit; flight time is (≈ 4 minutes of hover). Full throttle
is close to the ESC's continuous rating, so measure the current per motor on
the thrust stand. If it goes over about 32 A, lower `MAX_THROTTLE` in
`config.h`. The XT60 and 14 AWG leads are fine for the short bursts above
60 A that full throttle takes.

## Parts list

Full list with quantities and example parts: [`bom.csv`](bom.csv).
Prices are approximate US retail (Dec 2026); several items were sold out at the
reference store when checked, so compare a couple of shops.

| Group | Est. cost |
|---|---:|
| Vehicle (Teensy, 2 motors, ESC, props, battery, servos, IMU, rangefinder, UBEC, receiver, filament, hardware, wiring) | ~$320 |
| Tools you may already have or can borrow (transmitter, charger) | ~$115 |
| Later phases (thrust-stand load cell, optical flow, ESP32) | ~$33 |
| **Everything** | **~$470** |

The design doc's ~$250 target only works if you borrow the transmitter and
charger and use cheaper servos and a cheaper ESC; the savings levers listed
there still apply.
