// Arming and failsafe state machine. Pure logic: main.cpp feeds it the
// switches, sensor health and estimates every control step, and it decides
// whether the motors may spin. The kill switch outranks everything.
#pragma once

#include <stdint.h>

namespace mono {

enum class FlightState : uint8_t {
  DISARMED = 0,   // motors stopped, vanes centred
  ARMED = 1,      // pilot in control (any flight mode)
  FAILSAFE_LAND,  // RC link lost or battery empty: descend, then stop
  KILLED,         // kill switch or crash: motors stopped until reset
};

enum class StopReason : uint8_t {
  NONE = 0, PILOT_DISARM, KILL_SWITCH, TILT_LIMIT, IMU_STALE, RC_LOST_LOW,
  FAILSAFE_LANDED, FAILSAFE_TIMEOUT,
};

struct SafetyInputs {
  bool rc_ok = false;          // a valid RC frame arrived recently
  bool arm_switch = false;
  bool kill_switch = false;    // true = kill engaged
  float throttle_stick = 0;    // 0..1
  bool imu_ok = false;         // fresh IMU data
  float tilt_rad = 0;          // angle between body z and world z
  float height_m = 0;
  float cell_voltage = 4.0f;
  bool altitude_mode = false;  // ALT_HOLD or POS_HOLD (can land by itself)
};

struct SafetyConfig {
  float arm_max_throttle = 0.05f;
  float arm_max_tilt_rad = 0.175f;     // 10 deg
  float crash_tilt_rad = 0.61f;        // 35 deg
  float min_arm_cell_v = 3.6f;
  float low_cell_v = 3.3f;
  float low_cell_hold_s = 2.0f;
  float rc_timeout_s = 0.3f;
  float failsafe_ground_m = 0.30f;     // below this, RC loss just stops the motors
  float landed_height_m = 0.06f;
  float failsafe_max_s = 8.0f;
};

class Safety {
 public:
  explicit Safety(const SafetyConfig& cfg = SafetyConfig()) : cfg_(cfg) {}

  // Call once per control step. Returns the new state.
  FlightState update(const SafetyInputs& in, float dt);

  FlightState state() const { return state_; }
  StopReason lastStop() const { return reason_; }
  bool motorsMayRun() const {
    return state_ == FlightState::ARMED || state_ == FlightState::FAILSAFE_LAND;
  }
  // True for exactly one update() after arming (the caller resets integrators).
  bool justArmed() const { return just_armed_; }

 private:
  void stop(FlightState s, StopReason r);

  SafetyConfig cfg_;
  FlightState state_ = FlightState::DISARMED;
  StopReason reason_ = StopReason::NONE;
  bool prev_arm_ = true;  // require the arm switch to be cycled after power-up
  bool just_armed_ = false;
  float rc_lost_s_ = 0;
  float low_v_s_ = 0;
  float failsafe_s_ = 0;
};

const char* stateName(FlightState s);
const char* stopName(StopReason r);

}  // namespace mono
