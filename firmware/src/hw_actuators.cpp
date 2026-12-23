#include "config.h"
#include "dshot.h"
#include "hw.h"

namespace hw {

// ---- Servos: hardware PWM at SERVO_HZ ------------------------------------
static constexpr int kPwmBits = 15;
static constexpr float kPeriodUs = 1e6f / cfg::SERVO_HZ;

void servosBegin() {
  analogWriteResolution(kPwmBits);
  for (int i = 0; i < 4; ++i) {
    analogWriteFrequency(cfg::PIN_SERVO[i], cfg::SERVO_HZ);
    servoWriteMicros(i, cfg::SERVO_CAL[i].center_us);
  }
}

void servoWriteMicros(int i, float us) {
  const float duty = us / kPeriodUs * ((1 << kPwmBits) - 1);
  analogWrite(cfg::PIN_SERVO[i], static_cast<int>(duty + 0.5f));
}

// ---- DShot600, bit-banged on two pins of the same fast GPIO port ----------
// Pins 22 and 23 are both on GPIO6 (bits 24 and 25), so one register write
// drives both motor lines at once and a full pair of frames takes ~27 us.
// Timing comes from the 600 MHz cycle counter with interrupts briefly off.
static constexpr uint32_t kMaskUpper = CORE_PIN22_BITMASK;
static constexpr uint32_t kMaskLower = CORE_PIN23_BITMASK;
static_assert(cfg::PIN_MOTOR_UPPER == 22 && cfg::PIN_MOTOR_LOWER == 23,
              "hw_actuators.cpp assumes motor pins 22 and 23 (same GPIO port)");

void dshotBegin() {
  pinMode(cfg::PIN_MOTOR_UPPER, OUTPUT);
  pinMode(cfg::PIN_MOTOR_LOWER, OUTPUT);
  digitalWriteFast(cfg::PIN_MOTOR_UPPER, LOW);
  digitalWriteFast(cfg::PIN_MOTOR_LOWER, LOW);
}

FASTRUN void dshotWrite(uint16_t value_upper, uint16_t value_lower) {
  const uint16_t fu = mono::dshotFrame(value_upper);
  const uint16_t fl = mono::dshotFrame(value_lower);
  const uint32_t bit = F_CPU_ACTUAL / 600000;  // 1.667 us
  const uint32_t t0h = bit * 3 / 8;            // "0" high time 0.625 us
  const uint32_t t1h = bit * 3 / 4;            // "1" high time 1.25 us
  const uint32_t both = kMaskUpper | kMaskLower;

  noInterrupts();
  const uint32_t start = ARM_DWT_CYCCNT;
  for (int i = 15; i >= 0; --i) {
    const uint32_t t = start + static_cast<uint32_t>(15 - i) * bit;
    uint32_t zeros = 0;
    if (!((fu >> i) & 1)) zeros |= kMaskUpper;
    if (!((fl >> i) & 1)) zeros |= kMaskLower;
    while (static_cast<int32_t>(ARM_DWT_CYCCNT - t) < 0) {
    }
    CORE_PIN22_PORTSET = both;
    while (static_cast<int32_t>(ARM_DWT_CYCCNT - (t + t0h)) < 0) {
    }
    CORE_PIN22_PORTCLEAR = zeros;
    while (static_cast<int32_t>(ARM_DWT_CYCCNT - (t + t1h)) < 0) {
    }
    CORE_PIN22_PORTCLEAR = both;
  }
  interrupts();
}

}  // namespace hw
