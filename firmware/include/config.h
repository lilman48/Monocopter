// Wiring, rates and calibration. Change pins here only.
// The wiring diagram (docs/electronics.md) uses the same names.
#pragma once

#include <stdint.h>

#include "actuators.h"
#include "estimator.h"

namespace cfg {

// ---- Pins (Teensy 4.1) ----------------------------------------------------
constexpr uint8_t PIN_SERVO[4] = {2, 3, 4, 5};  // vane 1..4 (vane 1 on body +x)
constexpr uint8_t PIN_MOTOR_UPPER = 22;          // DShot, upper motor (spins CW from above)
constexpr uint8_t PIN_MOTOR_LOWER = 23;          // DShot, lower motor (spins CCW from above)
constexpr uint8_t PIN_FLOW_CS = 10;              // PMW3901 on SPI (11 MOSI, 12 MISO, 13 SCK)
constexpr uint8_t PIN_IMU_RESET = 15;            // BNO085 RST (I2C on Wire: 18 SDA, 19 SCL)
constexpr uint8_t PIN_VBAT = 41;                 // A17: battery voltage divider
constexpr uint8_t PIN_BUZZER = 33;               // optional active buzzer (arming beeps)
// RC receiver (CRSF/ExpressLRS): Serial1, pins 0 (RX1) and 1 (TX1).
// VL53L1X: Wire1, pins 17 (SDA1) and 16 (SCL1) - separate bus for the long leg wire.

// ---- Rates ----------------------------------------------------------------
constexpr uint32_t CONTROL_HZ = 200;     // must match params/controller.yaml rate_hz
// BNO085 on 400 kHz I2C: three reports at 400 Hz is close to what the bus and
// the chip's SHTP framing can carry, and dropped reports show up as jitter.
// Attitude and gyro at 200 Hz (the control rate) and acceleration at 100 Hz
// leave plenty of margin.
constexpr uint32_t IMU_REPORT_US = 5000;      // rotation vector + gyro, 200 Hz
constexpr uint32_t IMU_ACCEL_REPORT_US = 10000;  // linear acceleration, 100 Hz
constexpr uint32_t LOG_DIVIDER = 2;      // log every 2nd control step = 100 Hz
constexpr uint32_t CRSF_BAUD = 420000;
// Servo frame rate. 200 Hz suits most digital micro servos (and matches the
// control rate). CONFIRM in your servo's datasheet: some take 333 Hz, analog
// servos need 50 Hz, and too high a rate can overheat a servo that does not
// support it.
constexpr uint32_t SERVO_HZ = 200;

// ---- RC channel map (0-based, AETR order + AUX) ----------------------------
constexpr int CH_ROLL = 0, CH_PITCH = 1, CH_THROTTLE = 2, CH_YAW = 3;
constexpr int CH_ARM = 4;    // AUX1: 2-position arm switch
constexpr int CH_MODE = 5;   // AUX2: 3-position ATTITUDE / ALT_HOLD / POS_HOLD
constexpr int CH_KILL = 6;   // AUX3: 2-position kill switch (high = KILL)

// ---- Pilot input scaling --------------------------------------------------
constexpr float STICK_DEADBAND = 0.05f;
constexpr float MAX_CLIMB_M_S = 0.4f;     // ALT_HOLD climb/descent rate at full stick
constexpr float MAX_ALT_M = 2.0f;         // indoor ceiling for the altitude setpoint
constexpr float MAX_POS_RATE_M_S = 0.3f;  // POS_HOLD setpoint speed at full stick
constexpr float MAX_YAW_RATE = 1.0f;      // rad/s
constexpr float ATT_MODE_OMEGA_FRAC = 0.85f;  // ATTITUDE mode: full stick = 85% of max speed
constexpr float FAILSAFE_DESCENT_M_S = 0.3f;

// ---- Limits -----------------------------------------------------------------
// Highest throttle sent to the ESCs (0..1). The 2207 motors on 5" props draw
// about 30 A each at full throttle, close to the 35 A ESC rating. Measure the
// current on the thrust stand (docs/build-guide.md) and lower this if a motor
// goes over about 32 A.
constexpr float MAX_THROTTLE = 1.0f;
// The rangefinder counts as fresh for 200 ms after its last good reading.
constexpr uint32_t RANGE_FRESH_US = 200000;

// ---- Calibration (fill in from the bring-up checklist) ---------------------
// Battery divider: 10k over 1.5k -> 16.8 V reads as 2.19 V. CONFIRM resistor values.
constexpr float VBAT_DIVIDER = (10.0f + 1.5f) / 1.5f;
constexpr int BATTERY_CELLS = 4;

constexpr mono::ServoCal SERVO_CAL[4] = {
    {1500.0f, 573.0f, 1},
    {1500.0f, 573.0f, 1},
    {1500.0f, 573.0f, 1},
    {1500.0f, 573.0f, 1},
};

constexpr mono::MotorMap MOTOR_MAP = {229.0f, 0.04f};

// IMU mounting: rows map IMU axes to body axes. Identity = IMU x toward vane 1,
// z up. The BNO085 in the CAD sits on nylon standoffs under the core plate, on
// the spin axis about 125 mm above the centre of mass, chip facing down:
// rotated 180 deg about x. Linear acceleration measured there includes a small
// lever-arm term when the vehicle rotates; at hover rates it is under 0.05 m/s^2.
constexpr float IMU_TO_BODY[3][3] = {
    {1, 0, 0},
    {0, -1, 0},
    {0, 0, -1},
};

// Flow sensor on leg 1 (45 deg), looking down. Rotate its x/y into body x/y.
constexpr float FLOW_YAW_DEG = 45.0f;

}  // namespace cfg
