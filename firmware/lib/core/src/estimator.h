// State estimation: turns raw sensor readings into the 13-element state the
// controller expects.
//
//  attitude  BNO085 game rotation vector (on-chip fusion of gyro + accel)
//  rates     BNO085 calibrated gyroscope
//  altitude  VL53L1X range, tilt-corrected, fused with world-frame vertical
//            acceleration in a fixed-gain (steady-state Kalman) filter
//  x, y      PMW3901 optical flow: rotation-compensated flow x height gives
//            velocity, integrated to position (phase 7, position hold)
#pragma once

#include "flight_math.h"
#include "state.h"

namespace mono {

struct EstimatorConfig {
  // Sensor positions in the body frame, from the axis at floor level (m).
  // Both sensors sit on the leg-1 bracket, 0.1 m off the axis, so tilting the
  // vehicle moves them up/down and yawing it slides them sideways.
  float range_pos[3] = {0.0534f, 0.0767f, 0.0865f};  // VL53L1X lens
  float flow_pos[3] = {0.0647f, 0.0880f, 0.0865f};   // PMW3901 lens
  // Height of the centre of mass above the floor when landed (cad/mass_properties.md).
  // The estimate tracks the COM (what the controller was designed around),
  // offset so that it reads 0 sitting level on the legs.
  float com_z = 0.209f;
  float range_max_m = 2.5f;        // ignore readings beyond this (short mode)
  float alt_alpha = 0.30f;         // altitude correction gain per range sample
  float alt_beta_per_s = 3.0f;     // vertical-speed correction gain (1/s) per sample
  float flow_rad_per_count = 0.0021f;  // CONFIRM: calibrate with tools/flow_calibration.md
  float flow_min_height_m = 0.08f;     // below this the flow sensor can't focus
  float vel_lpf = 0.25f;           // first-order low-pass on flow velocity (0..1)
};

class Estimator {
 public:
  explicit Estimator(const EstimatorConfig& cfg = EstimatorConfig()) : cfg_(cfg) {}

  void reset();

  // IMU attitude (body-to-world quaternion) and body rates (rad/s).
  void updateAttitude(const Quat& q, const float rates_body[3]);
  void updateAttitude(const Euler& e, const float rates_body[3]);

  // Body-frame linear acceleration (gravity removed), m/s^2; dt since last call.
  void predict(const float lin_acc_body[3], float dt);

  // Raw laser range (m) along the body -z axis. Returns false if rejected.
  bool updateRange(float range_m);

  // Height (m) of the vehicle's floor reference that a range reading implies
  // at the current attitude (exposed for tests).
  float heightFromRange(float range_m) const;

  // Flow sensor counts since the last call, already rotated into body x/y,
  // and the time they cover (s).
  void updateFlow(float counts_x, float counts_y, float dt);

  // Pin the horizontal position to zero (on arming / entering POS_HOLD).
  void zeroPosition() { x_[X] = x_[Y] = 0; }

  const float* state() const { return x_; }
  float height() const { return x_[Z]; }
  const Euler& euler() const { return att_; }

 private:
  EstimatorConfig cfg_;
  float x_[N_STATE] = {};
  Euler att_;
};

}  // namespace mono
