#include "controller.h"

#include <math.h>

#include "flight_math.h"
#include "gains_generated.h"

namespace mono {

void CascadedController::reset() {
  z_int_ = 0;
  xy_int_[0] = xy_int_[1] = 0;
  roll_sp_ = pitch_sp_ = 0;
}

void CascadedController::step(const float x[N_STATE], const Setpoint& sp, float dt,
                              float u[N_INPUT]) {
  // Position loop, in the yaw-aligned frame.
  const float c = cosf(x[YAW]), s = sinf(x[YAW]);
  const float dx = x[X] - sp.x, dy = x[Y] - sp.y;
  const float e[6] = {
      c * dx + s * dy,          -s * dx + c * dy,          c * x[VX] + s * x[VY],
      -s * x[VX] + c * x[VY],   0.0f,                      0.0f,
  };
  xy_int_[0] = clampf(xy_int_[0] + e[0] * dt, -XY_INT_LIMIT, XY_INT_LIMIT);
  xy_int_[1] = clampf(xy_int_[1] + e[1] * dt, -XY_INT_LIMIT, XY_INT_LIMIT);
  const float ep[6] = {e[0], e[1], e[2], e[3], xy_int_[0], xy_int_[1]};
  float tilt[2];
  for (int i = 0; i < 2; ++i) {
    float acc = 0;
    for (int j = 0; j < 6; ++j) acc += K_POS[i][j] * ep[j];
    tilt[i] = clampf(-acc, -TILT_MAX_RAD, TILT_MAX_RAD);
  }
  roll_sp_ = tilt[0];
  pitch_sp_ = tilt[1];

  const float e_z = x[Z] - sp.z;
  z_int_ = clampf(z_int_ + e_z * dt, -Z_INT_LIMIT, Z_INT_LIMIT);
  hover(x, roll_sp_, pitch_sp_, sp.z, sp.yaw, u);
}

void CascadedController::stepHover(const float x[N_STATE], float roll_sp, float pitch_sp,
                                   float z_sp, float yaw_sp, float dt, float u[N_INPUT]) {
  roll_sp_ = clampf(roll_sp, -TILT_MAX_RAD, TILT_MAX_RAD);
  pitch_sp_ = clampf(pitch_sp, -TILT_MAX_RAD, TILT_MAX_RAD);
  z_int_ = clampf(z_int_ + (x[Z] - z_sp) * dt, -Z_INT_LIMIT, Z_INT_LIMIT);
  hover(x, roll_sp_, pitch_sp_, z_sp, yaw_sp, u);
}

void CascadedController::stepAttitude(const float x[N_STATE], float roll_sp, float pitch_sp,
                                      float yaw_sp, float omega_cmd, float u[N_INPUT]) {
  roll_sp_ = clampf(roll_sp, -TILT_MAX_RAD, TILT_MAX_RAD);
  pitch_sp_ = clampf(pitch_sp, -TILT_MAX_RAD, TILT_MAX_RAD);
  hover(x, roll_sp_, pitch_sp_, x[Z], yaw_sp, u);  // zero altitude error
  u[OMEGA_CMD] = clampf(omega_cmd, 0.0f, OMEGA_MAX_RAD_S);
}

void CascadedController::hover(const float x[N_STATE], float roll_sp, float pitch_sp,
                               float z_sp, float yaw_sp, float u[N_INPUT]) {
  const float e[9] = {
      x[ROLL] - roll_sp, x[PITCH] - pitch_sp, wrapAngle(x[YAW] - yaw_sp),
      x[P],              x[Q],                x[R],
      x[Z] - z_sp,       x[VZ],               z_int_,
  };
  for (int i = 0; i < N_INPUT; ++i) {
    float acc = 0;
    for (int j = 0; j < 9; ++j) acc += K_HOVER[i][j] * e[j];
    u[i] = U_TRIM[i] - acc;
  }
  for (int i = VANE1; i <= VANE4; ++i) u[i] = clampf(u[i], -VANE_MAX_RAD, VANE_MAX_RAD);
  u[OMEGA_CMD] = clampf(u[OMEGA_CMD], 0.0f, OMEGA_MAX_RAD_S);
}

}  // namespace mono
