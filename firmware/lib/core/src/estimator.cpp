#include "estimator.h"

namespace mono {

void Estimator::reset() {
  for (float& v : x_) v = 0;
  att_ = Euler();
}

void Estimator::updateAttitude(const Quat& q, const float rates_body[3]) {
  updateAttitude(quatToEuler(q), rates_body);
}

void Estimator::updateAttitude(const Euler& e, const float rates_body[3]) {
  att_ = e;
  x_[ROLL] = att_.roll;
  x_[PITCH] = att_.pitch;
  x_[YAW] = att_.yaw;
  x_[P] = rates_body[0];
  x_[Q] = rates_body[1];
  x_[R] = rates_body[2];
}

void Estimator::predict(const float lin_acc_body[3], float dt) {
  float a_w[3];
  bodyToWorld(att_, lin_acc_body, a_w);
  x_[Z] += x_[VZ] * dt + 0.5f * a_w[2] * dt * dt;
  x_[VZ] += a_w[2] * dt;
}

bool Estimator::updateRange(float range_m) {
  if (!(range_m > 0.0f) || range_m > cfg_.range_max_m) return false;
  const float tilt_cos = cosf(att_.roll) * cosf(att_.pitch);
  if (tilt_cos < 0.7f) return false;  // > ~45 deg: the beam no longer hits below us
  const float z_meas = range_m * tilt_cos - cfg_.range_offset_m;
  const float err = z_meas - x_[Z];
  x_[Z] += cfg_.alt_alpha * err;
  x_[VZ] += cfg_.alt_beta_per_s * err;
  return true;
}

void Estimator::updateFlow(float counts_x, float counts_y, float dt) {
  if (dt <= 0.0f) return;
  const float h = x_[Z] + cfg_.range_offset_m;  // sensor height above the floor
  if (h < cfg_.flow_min_height_m) {
    x_[VX] *= 0.9f;
    x_[VY] *= 0.9f;
    return;
  }
  // Apparent angular flow minus the part caused by the vehicle rotating.
  // Pitching nose-forward (q > 0) sweeps the image like moving +x.
  const float wx = counts_x * cfg_.flow_rad_per_count / dt - x_[Q];
  const float wy = counts_y * cfg_.flow_rad_per_count / dt + x_[P];
  const float vb[2] = {wx * h, wy * h};
  // Body -> world (yaw only; tilt is small in hover).
  const float c = cosf(att_.yaw), s = sinf(att_.yaw);
  const float vwx = c * vb[0] - s * vb[1];
  const float vwy = s * vb[0] + c * vb[1];
  x_[VX] += cfg_.vel_lpf * (vwx - x_[VX]);
  x_[VY] += cfg_.vel_lpf * (vwy - x_[VY]);
  x_[X] += x_[VX] * dt;
  x_[Y] += x_[VY] * dt;
}

}  // namespace mono
