// DShot frame encoding (the bit-banged output itself lives in src/hw_dshot.cpp).
// Frame: 11-bit value, 1 telemetry-request bit, 4-bit checksum.
// Values 1-47 are commands, 48-2047 are throttle; 0 means "motor stopped".
#pragma once

#include <stdint.h>

namespace mono {

constexpr uint16_t kDshotMin = 48;
constexpr uint16_t kDshotMax = 2047;

inline uint16_t dshotFrame(uint16_t value, bool telemetry = false) {
  const uint16_t v = static_cast<uint16_t>((value & 0x7FF) << 1) | (telemetry ? 1 : 0);
  const uint16_t crc = (v ^ (v >> 4) ^ (v >> 8)) & 0x0F;
  return static_cast<uint16_t>((v << 4) | crc);
}

// Throttle 0..1 -> DShot value. Exactly 0 stops the motor; anything above
// maps onto 48..2047.
inline uint16_t dshotThrottle(float t) {
  if (!(t > 0.0f)) return 0;
  if (t > 1.0f) t = 1.0f;
  return static_cast<uint16_t>(kDshotMin + t * (kDshotMax - kDshotMin) + 0.5f);
}

}  // namespace mono
