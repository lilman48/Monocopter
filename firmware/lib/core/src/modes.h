// Flight modes, picked with a 3-position switch.
#pragma once

#include <stdint.h>

namespace mono {

enum class FlightMode : uint8_t {
  ATTITUDE = 0,  // throttle stick sets motor speed; vanes hold attitude (gimbal stand)
  ALT_HOLD = 1,  // controller holds height; sticks lean the vehicle and climb/descend
  POS_HOLD = 2,  // controller holds position over the floor (needs optical flow)
};

inline FlightMode modeFromSwitch(float norm) {
  if (norm < -0.33f) return FlightMode::ATTITUDE;
  if (norm > 0.33f) return FlightMode::POS_HOLD;
  return FlightMode::ALT_HOLD;
}

}  // namespace mono
