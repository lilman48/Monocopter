// Converts controller outputs into hardware commands:
//   vane angle (rad)        -> servo pulse width (us), per-servo trim and direction
//   motor speed (rad/s)     -> throttle 0..1, compensated for battery voltage
#pragma once

#include <stdint.h>

namespace mono {

struct ServoCal {
  float center_us = 1500.0f;  // pulse that puts this vane at 0 deg (calibrate!)
  float us_per_rad = 573.0f;  // ~10 us per degree; CONFIRM for your servo
  int8_t direction = 1;       // +1 or -1 so positive angle = positive vane deflection
};

struct MotorMap {
  // Loaded motor speed per volt of battery at full throttle (rad/s/V).
  // ESTIMATE: 3665 rad/s at 16 V; replace with the thrust-stand fit.
  float omega_per_volt = 229.0f;
  float idle_throttle = 0.04f;  // spin floor while armed, so the ESC never stalls
};

inline float vaneToMicros(float angle_rad, const ServoCal& c) {
  float us = c.center_us + c.direction * c.us_per_rad * angle_rad;
  if (us < 900.0f) us = 900.0f;
  if (us > 2100.0f) us = 2100.0f;
  return us;
}

inline float omegaToThrottle(float omega_cmd, float vbat, const MotorMap& m) {
  if (vbat < 6.0f) vbat = 6.0f;  // sensor fault guard: never divide by ~0
  float t = omega_cmd / (m.omega_per_volt * vbat);
  if (t < m.idle_throttle) t = m.idle_throttle;
  if (t > 1.0f) t = 1.0f;
  return t;
}

}  // namespace mono
