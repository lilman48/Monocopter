// Small math helpers shared by the estimator and controller.
// Conventions match sim/src/monocopter_sim/dynamics.py: world z up, body z out
// of the top of the vehicle, ZYX (yaw-pitch-roll) Euler angles.
#pragma once

#include <math.h>

namespace mono {

constexpr float kPi = 3.14159265358979f;
constexpr float kGravity = 9.81f;

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Wrap to [-pi, pi).
inline float wrapAngle(float a) {
  a = fmodf(a + kPi, 2.0f * kPi);
  if (a < 0.0f) a += 2.0f * kPi;
  return a - kPi;
}

struct Quat {
  float w = 1, x = 0, y = 0, z = 0;
};

struct Euler {
  float roll = 0, pitch = 0, yaw = 0;
};

// Body-to-world quaternion -> ZYX Euler angles.
inline Euler quatToEuler(const Quat& q) {
  Euler e;
  e.roll = atan2f(2.0f * (q.w * q.x + q.y * q.z), 1.0f - 2.0f * (q.x * q.x + q.y * q.y));
  e.pitch = asinf(clampf(2.0f * (q.w * q.y - q.z * q.x), -1.0f, 1.0f));
  e.yaw = atan2f(2.0f * (q.w * q.z + q.x * q.y), 1.0f - 2.0f * (q.y * q.y + q.z * q.z));
  return e;
}

// Quaternion -> rotation matrix (same rotation).
inline void quatToMatrix(const Quat& q, float R[3][3]) {
  R[0][0] = 1 - 2 * (q.y * q.y + q.z * q.z);
  R[0][1] = 2 * (q.x * q.y - q.w * q.z);
  R[0][2] = 2 * (q.x * q.z + q.w * q.y);
  R[1][0] = 2 * (q.x * q.y + q.w * q.z);
  R[1][1] = 1 - 2 * (q.x * q.x + q.z * q.z);
  R[1][2] = 2 * (q.y * q.z - q.w * q.x);
  R[2][0] = 2 * (q.x * q.z - q.w * q.y);
  R[2][1] = 2 * (q.y * q.z + q.w * q.x);
  R[2][2] = 1 - 2 * (q.x * q.x + q.y * q.y);
}

// Body-to-world rotation matrix -> ZYX Euler angles.
inline Euler matrixToEuler(const float R[3][3]) {
  Euler e;
  e.roll = atan2f(R[2][1], R[2][2]);
  e.pitch = -asinf(clampf(R[2][0], -1.0f, 1.0f));
  e.yaw = atan2f(R[1][0], R[0][0]);
  return e;
}

// The IMU reports its own orientation. If it is mounted rotated (M maps IMU
// axes to body axes, v_body = M v_imu), the body's orientation is
// R_world_body = R_world_imu * M^T.
inline Euler imuToBodyEuler(const Quat& q_imu, const float M[3][3]) {
  float Rwi[3][3], Rwb[3][3];
  quatToMatrix(q_imu, Rwi);
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      Rwb[i][j] = Rwi[i][0] * M[j][0] + Rwi[i][1] * M[j][1] + Rwi[i][2] * M[j][2];
  return matrixToEuler(Rwb);
}

// Rotate a body-frame vector into the world frame with ZYX Euler angles.
inline void bodyToWorld(const Euler& e, const float b[3], float w[3]) {
  const float cr = cosf(e.roll), sr = sinf(e.roll);
  const float cp = cosf(e.pitch), sp = sinf(e.pitch);
  const float cy = cosf(e.yaw), sy = sinf(e.yaw);
  const float R[3][3] = {
      {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
      {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
      {-sp, cp * sr, cp * cr},
  };
  for (int i = 0; i < 3; ++i) w[i] = R[i][0] * b[0] + R[i][1] * b[1] + R[i][2] * b[2];
}

// Apply a fixed 3x3 rotation (sensor mounting) to a vector.
inline void rotate3(const float R[3][3], const float v[3], float out[3]) {
  for (int i = 0; i < 3; ++i) out[i] = R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2];
}

}  // namespace mono
