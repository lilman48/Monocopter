#include "safety.h"

namespace mono {

void Safety::stop(FlightState s, StopReason r) {
  state_ = s;
  reason_ = r;
}

FlightState Safety::update(const SafetyInputs& in, float dt) {
  just_armed_ = false;
  const bool arm_edge = in.arm_switch && !prev_arm_;
  prev_arm_ = in.arm_switch;
  rc_lost_s_ = in.rc_ok ? 0.0f : rc_lost_s_ + dt;
  low_v_s_ = (in.cell_voltage < cfg_.low_cell_v) ? low_v_s_ + dt : 0.0f;
  const bool rc_lost = rc_lost_s_ > cfg_.rc_timeout_s;

  // 1. Kill switch: highest priority, from any state, no conditions.
  if (in.rc_ok && in.kill_switch) {
    if (state_ != FlightState::KILLED) stop(FlightState::KILLED, StopReason::KILL_SWITCH);
    return state_;
  }

  switch (state_) {
    case FlightState::KILLED:
      // Leave only once the kill switch is released AND the arm switch is off.
      if (in.rc_ok && !in.kill_switch && !in.arm_switch) state_ = FlightState::DISARMED;
      break;

    case FlightState::DISARMED:
      if (arm_edge && in.rc_ok && !in.kill_switch && in.imu_ok &&
          in.throttle_stick <= cfg_.arm_max_throttle && in.tilt_rad <= cfg_.arm_max_tilt_rad &&
          in.cell_voltage >= cfg_.min_arm_cell_v) {
        state_ = FlightState::ARMED;
        reason_ = StopReason::NONE;
        just_armed_ = true;
      }
      break;

    case FlightState::ARMED:
      if (!in.imu_ok) {
        stop(FlightState::KILLED, StopReason::IMU_STALE);
      } else if (in.tilt_rad > cfg_.crash_tilt_rad) {
        stop(FlightState::KILLED, StopReason::TILT_LIMIT);
      } else if (rc_lost) {
        if (in.altitude_mode && in.height_m > cfg_.failsafe_ground_m) {
          state_ = FlightState::FAILSAFE_LAND;
          failsafe_s_ = 0;
        } else {
          stop(FlightState::DISARMED, StopReason::RC_LOST_LOW);
        }
      } else if (low_v_s_ > cfg_.low_cell_hold_s && in.altitude_mode) {
        state_ = FlightState::FAILSAFE_LAND;
        failsafe_s_ = 0;
      } else if (!in.arm_switch) {
        stop(FlightState::DISARMED, StopReason::PILOT_DISARM);
      }
      break;

    case FlightState::FAILSAFE_LAND:
      failsafe_s_ += dt;
      if (!in.imu_ok) {
        stop(FlightState::KILLED, StopReason::IMU_STALE);
      } else if (in.tilt_rad > cfg_.crash_tilt_rad) {
        stop(FlightState::KILLED, StopReason::TILT_LIMIT);
      } else if (in.height_m < cfg_.landed_height_m) {
        stop(FlightState::DISARMED, StopReason::FAILSAFE_LANDED);
      } else if (failsafe_s_ > cfg_.failsafe_max_s) {
        stop(FlightState::DISARMED, StopReason::FAILSAFE_TIMEOUT);
      } else if (in.rc_ok && !in.arm_switch) {
        stop(FlightState::DISARMED, StopReason::PILOT_DISARM);
      }
      break;
  }
  return state_;
}

const char* stateName(FlightState s) {
  switch (s) {
    case FlightState::DISARMED: return "DISARMED";
    case FlightState::ARMED: return "ARMED";
    case FlightState::FAILSAFE_LAND: return "FAILSAFE_LAND";
    case FlightState::KILLED: return "KILLED";
  }
  return "?";
}

const char* stopName(StopReason r) {
  switch (r) {
    case StopReason::NONE: return "none";
    case StopReason::PILOT_DISARM: return "pilot disarm";
    case StopReason::KILL_SWITCH: return "kill switch";
    case StopReason::TILT_LIMIT: return "tilt limit (crash)";
    case StopReason::IMU_STALE: return "IMU data stale";
    case StopReason::RC_LOST_LOW: return "RC lost near the ground";
    case StopReason::FAILSAFE_LANDED: return "failsafe landing complete";
    case StopReason::FAILSAFE_TIMEOUT: return "failsafe landing timed out";
  }
  return "?";
}

}  // namespace mono
