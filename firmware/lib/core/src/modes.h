// Flight modes, picked with a 3-position switch.
#pragma once

#include <stdint.h>

namespace mono {

enum class FlightMode : uint8_t {
  ATTITUDE = 0,  // throttle stick sets motor speed; vanes hold attitude (gimbal stand)
  ALT_HOLD = 1,  // controller holds height; sticks lean the vehicle and climb/descend
  POS_HOLD = 2,  // controller holds position over the floor (needs optical flow)
};

inline FlightMode modeFromSwitch(float norm);

// Which mode to fly in when the pilot moves the mode switch.
//  - Disarmed: any mode, except that an altitude mode needs a fresh
//    rangefinder reading (otherwise it stays in ATTITUDE, so it never arms
//    into an altitude mode that has no height).
//  - Armed in ALT_HOLD/POS_HOLD -> ATTITUDE is refused: ATTITUDE hands motor
//    speed straight to the throttle stick, which is usually at mid-stick while
//    holding height, so the switch would cut thrust by ~1/3 mid-air.
//  - Armed ATTITUDE -> an altitude mode only with a fresh rangefinder reading.
inline FlightMode nextMode(FlightMode current, FlightMode requested, bool armed,
                           bool range_fresh) {
  const bool wants_height = requested != FlightMode::ATTITUDE;
  if (!armed) return (wants_height && !range_fresh) ? FlightMode::ATTITUDE : requested;
  if (requested == current) return requested;
  if (requested == FlightMode::ATTITUDE) return current;
  if (current == FlightMode::ATTITUDE && !range_fresh) return current;
  return requested;
}

inline FlightMode modeFromSwitch(float norm) {
  if (norm < -0.33f) return FlightMode::ATTITUDE;
  if (norm > 0.33f) return FlightMode::POS_HOLD;
  return FlightMode::ALT_HOLD;
}

}  // namespace mono
