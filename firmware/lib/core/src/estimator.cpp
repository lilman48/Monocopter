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

float Estimator::heightFromRange(float range_m) const {
  const float sr = sinf(att_.roll), cr = cosf(att_.roll);
  const float sp = sinf(att_.pitch), cp = cosf(att_.pitch);
  // World-z row of the body-to-world rotation: [-sp, cp*sr, cp*cr].
  const float r31 = -sp, r32 = cp * sr, r33 = cp * cr;
  const float* s = cfg_.range_pos;
  const float c = cfg_.com_z;
  // The beam points along body -z, so the sensor is range*r33 above a flat
  // floor, and the COM is (R*(s - c)).z below the sensor.
  const float com_height = range_m * r33 - (r31 * s[0] + r32 * s[1] + r33 * (s[2] - c));
  return com_height - c;
}

bool Estimator::updateRange(float range_m) {
  if (!(range_m > 0.0f) || range_m > cfg_.range_max_m) return false;
  const float tilt_cos = cosf(att_.roll) * cosf(att_.pitch);
  if (tilt_cos < 0.7f) return false;  // > ~45 deg: the beam no longer hits below us
  const float z_meas = heightFromRange(range_m);
  const float err = z_meas - x_[Z];
  x_[Z] += cfg_.alt_alpha * err;
  x_[VZ] += cfg_.alt_beta_per_s * err;
  return true;
}

void Estimator::updateFlow(float counts_x, float counts_y, float dt) {
  if (dt <= 0.0f) return;
  const float h = x_[Z] + cfg_.flow_pos[2];  // sensor height above the floor (level)
  if (h < cfg_.flow_min_height_m) {
    x_[VX] *= 0.9f;
    x_[VY] *= 0.9f;
    return;
  }
  // Apparent angular flow minus the part caused by the vehicle rotating.
  // Pitching nose-forward (q > 0) sweeps the image like moving +x.
  const float wx = counts_x * cfg_.flow_rad_per_count / dt - x_[Q];
  const float wy = counts_y * cfg_.flow_rad_per_count / dt + x_[P];
  // That is the sensor's own velocity; the COM moves at v_sensor - w x (s - c),
  // which matters when the vehicle yaws or rocks (the sensor is 0.1 m out
  // and 0.12 m below the COM).
  const float* fp = cfg_.flow_pos;
  const float dz = fp[2] - cfg_.com_z;
  const float vb[2] = {wx * h - (x_[Q] * dz - x_[R] * fp[1]),
                       wy * h - (x_[R] * fp[0] - x_[P] * dz)};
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
