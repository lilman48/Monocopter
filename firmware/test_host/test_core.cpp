// Host-side tests of the flight core: build and run with `make -C firmware/test_host`.
#include "check.h"
#include "actuators.h"
#include "controller.h"
#include "crsf.h"
#include "dshot.h"
#include "estimator.h"
#include "flight_math.h"
#include "gains_generated.h"
#include "log_format.h"
#include "modes.h"
#include "safety.h"

using namespace mono;

// ---------------------------------------------------------------- math
TEST(wrap_angle_handles_the_seam) {
  CHECK_NEAR(wrapAngle(3.1f - (-3.1f)), 6.2f - 2 * kPi, 1e-5);
  CHECK_NEAR(wrapAngle(0.5f), 0.5f, 1e-6);
  CHECK_NEAR(wrapAngle(-7.0f), -7.0f + 2 * kPi, 1e-5);
}

TEST(quat_to_euler_round_trip) {
  // q for roll 0.2, pitch -0.1, yaw 1.0 (ZYX)
  const float r = 0.2f, p = -0.1f, y = 1.0f;
  Quat q;
  q.w = cosf(r / 2) * cosf(p / 2) * cosf(y / 2) + sinf(r / 2) * sinf(p / 2) * sinf(y / 2);
  q.x = sinf(r / 2) * cosf(p / 2) * cosf(y / 2) - cosf(r / 2) * sinf(p / 2) * sinf(y / 2);
  q.y = cosf(r / 2) * sinf(p / 2) * cosf(y / 2) + sinf(r / 2) * cosf(p / 2) * sinf(y / 2);
  q.z = cosf(r / 2) * cosf(p / 2) * sinf(y / 2) - sinf(r / 2) * sinf(p / 2) * cosf(y / 2);
  Euler e = quatToEuler(q);
  CHECK_NEAR(e.roll, r, 1e-5);
  CHECK_NEAR(e.pitch, p, 1e-5);
  CHECK_NEAR(e.yaw, y, 1e-5);
}

TEST(upside_down_imu_mount_reads_level) {
  // IMU flipped 180 deg about x (as mounted under the battery cage).
  const float M[3][3] = {{1, 0, 0}, {0, -1, 0}, {0, 0, -1}};
  Quat q_imu;  // the chip itself reports "rolled 180 deg"
  q_imu.w = 0.0f;
  q_imu.x = 1.0f;
  Euler e = imuToBodyEuler(q_imu, M);
  CHECK_NEAR(e.roll, 0.0f, 1e-5);
  CHECK_NEAR(e.pitch, 0.0f, 1e-5);
  CHECK_NEAR(fabsf(e.yaw), 0.0f, 1e-5);
  // matrix path agrees with the direct quaternion path
  Quat q;
  q.w = cosf(0.15f);
  q.y = sinf(0.15f);
  float R[3][3];
  quatToMatrix(q, R);
  CHECK_NEAR(matrixToEuler(R).pitch, quatToEuler(q).pitch, 1e-5);
}

// ---------------------------------------------------------------- controller
TEST(hover_at_trim_outputs_trim) {
  CascadedController c;
  float x[N_STATE] = {};
  float u[N_INPUT];
  c.step(x, Setpoint(), 0.005f, u);
  for (int i = 0; i < 4; ++i) CHECK_NEAR(u[i], 0.0f, 1e-7);
  CHECK_NEAR(u[OMEGA_CMD], U_TRIM[OMEGA_CMD], 1e-3);
}

TEST(roll_error_moves_vanes_1_and_3_opposite) {
  CascadedController c;
  float x[N_STATE] = {};
  x[ROLL] = 0.05f;
  float u[N_INPUT];
  c.stepHover(x, 0, 0, 0, 0, 0.005f, u);
  CHECK(u[VANE1] * u[VANE3] < 0);
  CHECK_NEAR(u[VANE2], 0.0f, 1e-7);
  CHECK_NEAR(u[VANE4], 0.0f, 1e-7);
}

TEST(outputs_are_clamped) {
  CascadedController c;
  float x[N_STATE] = {};
  x[ROLL] = 1.0f;
  x[Z] = -5.0f;
  float u[N_INPUT];
  c.stepHover(x, 0, 0, 0, 0, 0.005f, u);
  for (int i = 0; i < 4; ++i) CHECK(fabsf(u[i]) <= VANE_MAX_RAD + 1e-6f);
  CHECK(u[OMEGA_CMD] <= OMEGA_MAX_RAD_S);
}

TEST(altitude_integrator_is_clamped_on_the_ground) {
  CascadedController c;
  float x[N_STATE] = {};
  float u[N_INPUT];
  Setpoint sp;
  sp.z = 1.0f;  // sitting on the floor, asked to be 1 m up, for 60 s
  for (int k = 0; k < 12000; ++k) c.step(x, sp, 0.005f, u);
  CHECK_NEAR(c.zIntegral(), -Z_INT_LIMIT, 1e-6);
}

TEST(attitude_mode_passes_motor_speed_through) {
  CascadedController c;
  float x[N_STATE] = {};
  x[Z] = 3.0f;  // altitude error must not matter on the gimbal stand
  float u[N_INPUT];
  c.stepAttitude(x, 0, 0, 0, 1234.0f, u);
  CHECK_NEAR(u[OMEGA_CMD], 1234.0f, 1e-3);
  CHECK_NEAR(c.zIntegral(), 0.0f, 1e-9);
}

// ---------------------------------------------------------------- estimator
TEST(range_is_tilt_corrected_and_converges) {
  Estimator est;
  Quat level;
  float rates[3] = {0, 0, 0};
  est.updateAttitude(level, rates);
  for (int k = 0; k < 100; ++k) est.updateRange(0.5865f);
  CHECK_NEAR(est.height(), 0.5f, 1e-3);
  // 30 deg pitch: slant range is longer, height is the same
  Quat tilted;
  tilted.w = cosf(0.2618f);
  tilted.y = sinf(0.2618f);
  est.updateAttitude(tilted, rates);
  const EstimatorConfig c;
  const float h_sensor = 0.5f + c.com_z - c.range_pos[0] * sinf(0.5236f) +
                         (c.range_pos[2] - c.com_z) * cosf(0.5236f);
  for (int k = 0; k < 100; ++k) est.updateRange(h_sensor / cosf(0.5236f));
  CHECK_NEAR(est.height(), 0.5f, 2e-3);
}

TEST(range_lever_arm_is_corrected) {
  // The sensor is ~0.1 m off the axis: a 10 deg roll moves it 1.3 cm up or
  // down. The estimate of the vehicle's height must not change.
  Estimator est;
  float rates[3] = {0, 0, 0};
  Euler e;
  est.updateAttitude(e, rates);
  const float level = est.heightFromRange(0.5865f);
  CHECK_NEAR(level, 0.5f, 1e-4);
  e.roll = 0.1745f;
  est.updateAttitude(e, rates);
  // Geometry: the sensor rises by sy*sin(roll) (plus a tiny sz term); the beam
  // is slanted, so it reads (h_sensor)/cos(roll).
  const EstimatorConfig c;
  // COM height for "z = 0.5" is 0.5 + com_z; the sensor sits at (s - c) from it.
  const float cz = 0.5f + c.com_z;
  const float h_sensor = cz + c.range_pos[1] * sinf(0.1745f) +
                         (c.range_pos[2] - c.com_z) * cosf(0.1745f);
  CHECK_NEAR(est.heightFromRange(h_sensor / cosf(0.1745f)), 0.5f, 1e-4);
}

TEST(mode_switch_rules) {
  using M = FlightMode;
  CHECK(nextMode(M::ALT_HOLD, M::ATTITUDE, false, true) == M::ATTITUDE);  // disarmed: anything
  CHECK(nextMode(M::ALT_HOLD, M::ATTITUDE, true, true) == M::ALT_HOLD);   // armed: refused
  CHECK(nextMode(M::POS_HOLD, M::ATTITUDE, true, true) == M::POS_HOLD);
  CHECK(nextMode(M::ATTITUDE, M::ALT_HOLD, true, false) == M::ATTITUDE);  // no range: refused
  CHECK(nextMode(M::ATTITUDE, M::ALT_HOLD, true, true) == M::ALT_HOLD);
  CHECK(nextMode(M::ALT_HOLD, M::POS_HOLD, true, false) == M::POS_HOLD);
  CHECK(nextMode(M::ATTITUDE, M::ALT_HOLD, false, false) == M::ATTITUDE);  // can't arm into it blind
  CHECK(nextMode(M::ATTITUDE, M::POS_HOLD, false, true) == M::POS_HOLD);
}

TEST(range_rejects_bad_readings) {
  Estimator est;
  CHECK(!est.updateRange(0.0f));
  CHECK(!est.updateRange(9.0f));
  CHECK(!est.updateRange(NAN));
}

TEST(vertical_acceleration_integrates) {
  Estimator est;
  Quat level;
  float rates[3] = {0, 0, 0}, acc[3] = {0, 0, 1.0f};
  est.updateAttitude(level, rates);
  for (int k = 0; k < 200; ++k) est.predict(acc, 0.005f);  // 1 s at 1 m/s^2
  CHECK_NEAR(est.state()[VZ], 1.0f, 1e-4);
  CHECK_NEAR(est.state()[Z], 0.5f, 1e-3);
}

// ---------------------------------------------------------------- CRSF
static void makeRcFrame(const uint16_t ch[16], uint8_t out[26]) {
  out[0] = 0xC8;
  out[1] = 24;
  out[2] = 0x16;
  uint32_t acc = 0;
  int bits = 0, o = 3;
  for (int i = 0; i < 16; ++i) {
    acc |= static_cast<uint32_t>(ch[i] & 0x7FF) << bits;
    bits += 11;
    while (bits >= 8) {
      out[o++] = acc & 0xFF;
      acc >>= 8;
      bits -= 8;
    }
  }
  out[25] = crc8DvbS2(&out[2], 23);
}

TEST(crsf_decodes_channels) {
  uint16_t ch[16];
  for (int i = 0; i < 16; ++i) ch[i] = 172 + i * 100;
  ch[2] = 1811;
  uint8_t f[26];
  makeRcFrame(ch, f);
  CrsfParser p;
  bool done = false;
  p.push(0x00);  // junk before the frame is skipped
  for (int i = 0; i < 26; ++i) done = p.push(f[i]);
  CHECK(done);
  for (int i = 0; i < 16; ++i) CHECK(p.raw(i) == ch[i]);
  CHECK_NEAR(p.unit(2), 1.0f, 1e-6);
  CHECK_NEAR(p.norm(0), -1.0f, 1e-6);
}

TEST(crsf_rejects_bad_crc) {
  uint16_t ch[16] = {};
  uint8_t f[26];
  makeRcFrame(ch, f);
  f[10] ^= 0x40;
  CrsfParser p;
  bool done = false;
  for (int i = 0; i < 26; ++i) done = p.push(f[i]);
  CHECK(!done);
  CHECK(p.badFrames() == 1);
}

// ---------------------------------------------------------------- DShot
TEST(dshot_frames) {
  // Known value: throttle 1046, no telemetry -> 0x82C6 (checksum 0110)
  CHECK(dshotFrame(1046) == 0x82C6);
  CHECK(dshotThrottle(0.0f) == 0);
  CHECK(dshotThrottle(-1.0f) == 0);
  CHECK(dshotThrottle(1e-6f) == kDshotMin);
  CHECK(dshotThrottle(1.0f) == kDshotMax);
  CHECK(dshotThrottle(2.0f) == kDshotMax);
}

// ---------------------------------------------------------------- actuators
TEST(servo_and_throttle_maps) {
  ServoCal c;
  CHECK_NEAR(vaneToMicros(0.0f, c), 1500.0f, 1e-3);
  c.direction = -1;
  CHECK(vaneToMicros(0.1f, c) < 1500.0f);
  CHECK_NEAR(vaneToMicros(10.0f, c), 900.0f, 1e-3);
  MotorMap m;
  CHECK_NEAR(omegaToThrottle(229.0f * 16.0f, 16.0f, m), 1.0f, 1e-5);
  CHECK_NEAR(omegaToThrottle(229.0f * 8.0f, 16.0f, m), 0.5f, 1e-5);
  CHECK_NEAR(omegaToThrottle(0.0f, 16.0f, m), m.idle_throttle, 1e-6);
  CHECK(omegaToThrottle(3000.0f, 0.0f, m) <= 1.0f);  // dead voltage sensor
}

// ---------------------------------------------------------------- safety
static SafetyInputs readyToArm() {
  SafetyInputs in;
  in.rc_ok = true;
  in.imu_ok = true;
  in.cell_voltage = 4.1f;
  return in;
}

TEST(arming_needs_a_switch_cycle_and_low_throttle) {
  Safety s;
  SafetyInputs in = readyToArm();
  in.arm_switch = true;  // switch already up at power-on: must not arm
  CHECK(s.update(in, 0.005f) == FlightState::DISARMED);
  in.arm_switch = false;
  s.update(in, 0.005f);
  in.arm_switch = true;
  in.throttle_stick = 0.5f;  // throttle up: refuse
  CHECK(s.update(in, 0.005f) == FlightState::DISARMED);
  in.arm_switch = false;
  in.throttle_stick = 0.0f;
  s.update(in, 0.005f);
  in.arm_switch = true;
  CHECK(s.update(in, 0.005f) == FlightState::ARMED);
  CHECK(s.justArmed());
}

static Safety armed(SafetyInputs& in) {
  Safety s;
  in = readyToArm();
  s.update(in, 0.005f);
  in.arm_switch = true;
  s.update(in, 0.005f);
  return s;
}

TEST(kill_switch_wins_and_latches) {
  SafetyInputs in;
  Safety s = armed(in);
  in.kill_switch = true;
  CHECK(s.update(in, 0.005f) == FlightState::KILLED);
  CHECK(!s.motorsMayRun());
  in.kill_switch = false;  // releasing kill alone does not restart the motors
  CHECK(s.update(in, 0.005f) == FlightState::KILLED);
  in.arm_switch = false;
  CHECK(s.update(in, 0.005f) == FlightState::DISARMED);
}

TEST(tilt_and_stale_imu_stop_motors) {
  SafetyInputs in;
  Safety s = armed(in);
  in.tilt_rad = 0.8f;
  CHECK(s.update(in, 0.005f) == FlightState::KILLED);
  CHECK(s.lastStop() == StopReason::TILT_LIMIT);
  Safety s2 = armed(in);
  in.tilt_rad = 0;
  in.imu_ok = false;
  CHECK(s2.update(in, 0.005f) == FlightState::KILLED);
}

TEST(rc_loss_lands_when_high_and_stops_when_low) {
  SafetyInputs in;
  Safety s = armed(in);
  in.altitude_mode = true;
  in.height_m = 1.0f;
  in.rc_ok = false;
  for (int k = 0; k < 40; ++k) s.update(in, 0.005f);  // 0.2 s: still trusting the link
  CHECK(s.state() == FlightState::ARMED);
  for (int k = 0; k < 40; ++k) s.update(in, 0.005f);
  CHECK(s.state() == FlightState::FAILSAFE_LAND);
  in.height_m = 0.03f;
  CHECK(s.update(in, 0.005f) == FlightState::DISARMED);
  CHECK(s.lastStop() == StopReason::FAILSAFE_LANDED);

  Safety low = armed(in);
  in.height_m = 0.1f;
  in.rc_ok = false;
  for (int k = 0; k < 80; ++k) low.update(in, 0.005f);
  CHECK(low.state() == FlightState::DISARMED);
}

// ---------------------------------------------------------------- log
TEST(log_record_crc) {
  LogRecord r = {};
  r.t_us = 123456;
  sealRecord(r);
  CHECK(r.magic == kLogMagic);
  CHECK(r.crc == crc16Ccitt(reinterpret_cast<const uint8_t*>(&r), sizeof(r) - 2));
  CHECK(crc16Ccitt(reinterpret_cast<const uint8_t*>("123456789"), 9) == 0x29B1);
}

int main() {
  RUN(wrap_angle_handles_the_seam);
  RUN(quat_to_euler_round_trip);
  RUN(upside_down_imu_mount_reads_level);
  RUN(hover_at_trim_outputs_trim);
  RUN(roll_error_moves_vanes_1_and_3_opposite);
  RUN(outputs_are_clamped);
  RUN(altitude_integrator_is_clamped_on_the_ground);
  RUN(attitude_mode_passes_motor_speed_through);
  RUN(range_is_tilt_corrected_and_converges);
  RUN(range_lever_arm_is_corrected);
  RUN(mode_switch_rules);
  RUN(range_rejects_bad_readings);
  RUN(vertical_acceleration_integrates);
  RUN(crsf_decodes_channels);
  RUN(crsf_rejects_bad_crc);
  RUN(dshot_frames);
  RUN(servo_and_throttle_maps);
  RUN(arming_needs_a_switch_cycle_and_low_throttle);
  RUN(kill_switch_wins_and_latches);
  RUN(tilt_and_stale_imu_stop_motors);
  RUN(rc_loss_lands_when_high_and_stops_when_low);
  RUN(log_record_crc);
  printf("\n%d checks, %d failed\n", g_checks, g_failures);
  return g_failures ? 1 : 0;
}
