// The cascaded LQR flight controller: a line-by-line port of
// sim/src/monocopter_sim/controller.py. Gains come only from the generated
// header (include/gains_generated.h); they are never typed in by hand.
//
// sim/tests/test_firmware_parity.py compiles this file and checks it against
// the Python controller, so the code that flies is the code that was simulated.
#pragma once

#include "state.h"

namespace mono {

class CascadedController {
 public:
  CascadedController() { reset(); }

  void reset();

  // Full controller (POS_HOLD): position loop -> roll/pitch setpoints -> hover loop.
  void step(const float x[N_STATE], const Setpoint& sp, float dt, float u[N_INPUT]);

  // Hover loop only, with roll/pitch setpoints given directly (ALT_HOLD:
  // the pilot's sticks lean the vehicle, the controller holds height).
  void stepHover(const float x[N_STATE], float roll_sp, float pitch_sp, float z_sp,
                 float yaw_sp, float dt, float u[N_INPUT]);

  // Attitude only (gimbal stand, ATTITUDE mode): the vanes hold attitude,
  // the motor speed is passed through from the throttle stick. The altitude
  // integrator is frozen.
  void stepAttitude(const float x[N_STATE], float roll_sp, float pitch_sp, float yaw_sp,
                    float omega_cmd, float u[N_INPUT]);

  float zIntegral() const { return z_int_; }
  float rollSetpoint() const { return roll_sp_; }
  float pitchSetpoint() const { return pitch_sp_; }

 private:
  void hover(const float x[N_STATE], float roll_sp, float pitch_sp, float z_sp, float yaw_sp,
             float u[N_INPUT]);

  float z_int_ = 0;
  float xy_int_[2] = {0, 0};
  float roll_sp_ = 0, pitch_sp_ = 0;
};

}  // namespace mono
