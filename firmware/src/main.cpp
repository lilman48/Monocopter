// Monocopter flight firmware - Teensy 4.1.
//
// One loop, three jobs:
//   always      read the radio, drain the IMU, read the rangefinder, write the log
//   200 Hz      estimate -> safety -> controller -> servos + motors
//   10 Hz       status line on USB serial (and bench commands while disarmed)
//
// All decisions (control law, failsafes, estimation) live in lib/core and are
// tested on a PC; see firmware/test_host and sim/tests/test_firmware_parity.py.
//
// SAFETY: props OFF for every bench test. The kill switch (AUX3) stops the
// motors from any state. Read docs/build-guide.md before the first spin-up.

#include <Arduino.h>

#include "config.h"
#include "controller.h"
#include "crsf.h"
#include "dshot.h"
#include "estimator.h"
#include "gains_generated.h"
#include "hw.h"
#include "log_format.h"
#include "modes.h"
#include "safety.h"

using namespace mono;

static_assert(cfg::CONTROL_HZ == static_cast<uint32_t>(CONTROL_RATE_HZ),
              "config.h CONTROL_HZ must match params/controller.yaml rate_hz");

namespace {

constexpr float kDt = 1.0f / cfg::CONTROL_HZ;
constexpr uint32_t kPeriodUs = 1000000 / cfg::CONTROL_HZ;
constexpr uint32_t kRcFreshUs = 100000;   // a frame within 100 ms counts as "link ok"
constexpr uint32_t kImuFreshUs = 50000;   // attitude within 50 ms counts as "IMU ok"

CrsfParser rc;
Estimator est;
CascadedController ctrl;
Safety safety;
hw::ImuSample imu;

FlightMode mode = FlightMode::ATTITUDE;
Setpoint sp;
bool airborne_request = false;  // altitude modes: false = sit on the ground at idle
float throttle_sent = 0;
float last_range = 0;
uint32_t last_range_us = 0;
float vbat = 0;
float u[N_INPUT] = {0, 0, 0, 0, 0};
uint32_t last_rc_us = 0;
uint32_t loop_us = 0, ticks = 0;
bool range_ok = false, flow_ok = false, imu_ok = false, log_ok = false;

// Bench override of the vanes while disarmed ("vane 1 10" over USB).
float bench_vane_deg[4] = {0, 0, 0, 0};

float deadband(float v) {
  if (fabsf(v) < cfg::STICK_DEADBAND) return 0.0f;
  return (v - copysignf(cfg::STICK_DEADBAND, v)) / (1.0f - cfg::STICK_DEADBAND);
}

void outputsOff() {
  hw::dshotWrite(0, 0);
  throttle_sent = 0;
  for (int i = 0; i < 4; ++i)
    hw::servoWriteMicros(i, vaneToMicros(bench_vane_deg[i] * DEG_TO_RAD, cfg::SERVO_CAL[i]));
}

void outputsOn(const float cmd[N_INPUT]) {
  for (int i = 0; i < 4; ++i) hw::servoWriteMicros(i, vaneToMicros(cmd[i], cfg::SERVO_CAL[i]));
  throttle_sent = fminf(omegaToThrottle(cmd[OMEGA_CMD], vbat, cfg::MOTOR_MAP), cfg::MAX_THROTTLE);
  const uint16_t d = dshotThrottle(throttle_sent);
  // Both motors get the same command: the counter-rotating pair cancels torque,
  // and the vanes do all the steering (including yaw).
  hw::dshotWrite(d, d);
}

void onArmed(const float* x) {
  ctrl.reset();
  est.zeroPosition();
  sp = Setpoint();
  sp.z = 0;
  sp.yaw = x[YAW];
  airborne_request = false;
  for (float& b : bench_vane_deg) b = 0;
}

void onModeChange(FlightMode from, FlightMode to, const float* x) {
  (void)from;
  sp.x = x[X];
  sp.y = x[Y];
  sp.z = x[Z];
  sp.yaw = x[YAW];
  if (to == FlightMode::POS_HOLD) {
    est.zeroPosition();
    sp.x = sp.y = 0;
  }
  airborne_request = x[Z] > 0.05f;
}

// One control step: everything at 200 Hz.
void controlStep() {
  const uint32_t t_start = micros();
  const uint32_t now = t_start;

  // ---- Sensors that are sampled at the control rate ---------------------
  vbat = hw::batteryVolts();
  float fdx = 0, fdy = 0;
  if (flow_ok) {
    hw::flowRead(fdx, fdy);
    est.updateFlow(fdx, fdy, kDt);
  }
  const float* x = est.state();

  // ---- Pilot inputs -----------------------------------------------------
  // Stick directions: pitch forward = lean toward body +x (vane 1),
  // roll right = lean toward body -y, yaw right = turn clockwise from above.
  // ExpressLRS keeps sending its last channels for a moment after the link
  // drops (and forever if its failsafe is set to "Last position"), so once the
  // receiver reports link statistics, also require a nonzero link quality.
  // Set the receiver's failsafe to "No Pulses" (docs/build-guide.md).
  const bool rc_ok = (now - last_rc_us) < kRcFreshUs &&
                     (!rc.hasLinkStats() || rc.linkQuality() > 0);
  const bool range_fresh = range_ok && (now - last_range_us) < cfg::RANGE_FRESH_US;
  const float st_roll = deadband(rc.norm(cfg::CH_ROLL));
  const float st_pitch = deadband(rc.norm(cfg::CH_PITCH));
  const float st_thr = rc.unit(cfg::CH_THROTTLE);
  const float st_yaw = deadband(rc.norm(cfg::CH_YAW));
  const FlightMode new_mode = modeFromSwitch(rc.norm(cfg::CH_MODE));

  // ---- Safety -----------------------------------------------------------
  imu_ok = (now - imu.att_us) < kImuFreshUs;
  SafetyInputs si;
  si.rc_ok = rc_ok;
  si.arm_switch = rc.norm(cfg::CH_ARM) > 0.5f;
  si.kill_switch = rc.norm(cfg::CH_KILL) > 0.5f;
  si.throttle_stick = st_thr;
  si.imu_ok = imu_ok;
  si.tilt_rad = acosf(clampf(cosf(x[ROLL]) * cosf(x[PITCH]), -1.0f, 1.0f));
  si.height_m = x[Z];
  si.cell_voltage = vbat / cfg::BATTERY_CELLS;
  si.altitude_mode = (mode != FlightMode::ATTITUDE) && range_fresh;
  safety.update(si, kDt);
  if (safety.justArmed()) onArmed(x);

  // Mode switch. While armed, the vehicle never drops back to ATTITUDE (whose
  // throttle comes straight from the stick, usually centred in the altitude
  // modes, so the switch would cut thrust in mid air), and it only enters an
  // altitude mode with a fresh height reading. See nextMode() in modes.h.
  if (rc_ok) {
    const FlightMode next = nextMode(mode, new_mode, safety.motorsMayRun(), range_fresh);
    if (next != mode) {
      onModeChange(mode, next, x);
      mode = next;
    }
  }

  // ---- Control ------------------------------------------------------------
  if (!safety.motorsMayRun()) {
    outputsOff();
  } else if (safety.state() == FlightState::FAILSAFE_LAND) {
    sp.z = fmaxf(sp.z - cfg::FAILSAFE_DESCENT_M_S * kDt, -0.2f);
    ctrl.stepHover(x, 0, 0, sp.z, sp.yaw, kDt, u);
    outputsOn(u);
  } else if (mode == FlightMode::ATTITUDE) {
    sp.yaw = wrapAngle(sp.yaw - st_yaw * cfg::MAX_YAW_RATE * kDt);
    const float omega = st_thr * cfg::ATT_MODE_OMEGA_FRAC * OMEGA_MAX_RAD_S;
    ctrl.stepAttitude(x, st_roll * TILT_MAX_RAD, st_pitch * TILT_MAX_RAD, sp.yaw, omega, u);
    outputsOn(u);
  } else {
    // ALT_HOLD / POS_HOLD: throttle stick centred = hold height.
    const float climb = deadband(2.0f * st_thr - 1.0f) * cfg::MAX_CLIMB_M_S;
    sp.z = clampf(sp.z + climb * kDt, 0.0f, cfg::MAX_ALT_M);
    sp.yaw = wrapAngle(sp.yaw - st_yaw * cfg::MAX_YAW_RATE * kDt);
    if (sp.z > 0.05f) airborne_request = true;
    if (!airborne_request || (sp.z < 0.02f && x[Z] < 0.05f)) {
      // On the ground: idle, vanes centred, integrators empty.
      airborne_request = false;
      ctrl.reset();
      float idle[N_INPUT] = {0, 0, 0, 0, 0};
      outputsOn(idle);
    } else if (mode == FlightMode::POS_HOLD && flow_ok && x[Z] > 0.12f) {
      // Sticks move the position setpoint, in the vehicle's yaw frame.
      const float c = cosf(x[YAW]), s = sinf(x[YAW]);
      const float fwd = st_pitch * cfg::MAX_POS_RATE_M_S * kDt;
      const float right = st_roll * cfg::MAX_POS_RATE_M_S * kDt;
      sp.x += c * fwd + s * right;
      sp.y += s * fwd - c * right;
      ctrl.step(x, sp, kDt, u);
      outputsOn(u);
    } else {
      ctrl.stepHover(x, st_roll * TILT_MAX_RAD, st_pitch * TILT_MAX_RAD, sp.z, sp.yaw, kDt, u);
      outputsOn(u);
    }
  }

  loop_us = micros() - t_start;

  // ---- Log --------------------------------------------------------------
  if (++ticks % cfg::LOG_DIVIDER == 0 && safety.state() != FlightState::DISARMED) {
    LogRecord r = {};
    r.state = static_cast<uint8_t>(safety.state());
    r.mode = static_cast<uint8_t>(mode);
    r.stop_reason = static_cast<uint8_t>(safety.lastStop());
    r.rc_lq = rc.linkQuality();
    r.flags = (range_ok ? 1 : 0) | (flow_ok ? 2 : 0) | (rc_ok ? 4 : 0);
    r.t_us = now;
    for (int i = 0; i < N_STATE; ++i) r.x[i] = x[i];
    for (int i = 0; i < N_INPUT; ++i) r.u[i] = u[i];
    r.sp[0] = sp.x;
    r.sp[1] = sp.y;
    r.sp[2] = sp.z;
    r.sp[3] = sp.yaw;
    r.range_m = last_range;
    r.vbat = vbat;
    r.throttle = throttle_sent;
    r.sticks[0] = st_roll;
    r.sticks[1] = st_pitch;
    r.sticks[2] = st_thr;
    r.sticks[3] = st_yaw;
    r.loop_us = static_cast<uint16_t>(loop_us > 65535 ? 65535 : loop_us);
    sealRecord(r);
    hw::logAppend(&r, sizeof(r));
  }
}

// ---- USB serial: status and bench commands -----------------------------
void printStatus() {
  const float* x = est.state();
  Serial.printf("%-13s %-8s rc:%s lq:%3u  rpy:%6.1f %6.1f %6.1f deg  z:%5.2f m  vbat:%5.2f V  "
                "thr:%4.2f  loop:%3lu us  stop:%s\n",
                stateName(safety.state()),
                mode == FlightMode::ATTITUDE ? "ATT" : (mode == FlightMode::ALT_HOLD ? "ALT" : "POS"),
                (micros() - last_rc_us) < kRcFreshUs ? "ok" : "--", rc.linkQuality(),
                x[ROLL] * RAD_TO_DEG, x[PITCH] * RAD_TO_DEG, x[YAW] * RAD_TO_DEG, x[Z], vbat,
                throttle_sent, static_cast<unsigned long>(loop_us), stopName(safety.lastStop()));
}

void benchCommand() {
  static char line[48];
  static int n = 0;
  while (Serial.available()) {
    const char c = Serial.read();
    if (c != '\n' && c != '\r' && n < 47) {
      line[n++] = c;
      continue;
    }
    line[n] = 0;
    n = 0;
    if (safety.state() != FlightState::DISARMED) {
      Serial.println("bench commands only work while DISARMED");
      continue;
    }
    int vane = 0;
    float deg = 0;
    if (sscanf(line, "vane %d %f", &vane, &deg) == 2 && vane >= 1 && vane <= 4) {
      bench_vane_deg[vane - 1] = clampf(deg, -25.0f, 25.0f);
      Serial.printf("vane %d -> %.1f deg\n", vane, bench_vane_deg[vane - 1]);
    } else if (strcmp(line, "center") == 0) {
      for (float& b : bench_vane_deg) b = 0;
      Serial.println("vanes centred");
    } else if (strcmp(line, "sensors") == 0) {
      Serial.printf("imu:%d range:%d (%.3f m) flow:%d log:%d (%s)\n", imu_ok, range_ok,
                    last_range, flow_ok, log_ok, hw::logName());
    } else if (line[0]) {
      Serial.println("commands: vane <1-4> <deg> | center | sensors");
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  hw::dshotBegin();
  hw::servosBegin();
  Serial1.begin(cfg::CRSF_BAUD);
  analogReadResolution(12);
  pinMode(cfg::PIN_BUZZER, OUTPUT);

  imu_ok = hw::imuBegin();
  range_ok = hw::rangeBegin();
  flow_ok = hw::flowBegin();
  log_ok = hw::logBegin();
  // ESCs arm after a stretch of "motor stopped" frames. Send them last, so no
  // long gap (sensor start-up takes up to a second) follows before the loop
  // keeps sending them every 5 ms.
  for (int i = 0; i < 250; ++i) {
    hw::dshotWrite(0, 0);
    delay(2);
  }
  Serial.printf("monocopter: imu %s, range %s, flow %s, log %s\n", imu_ok ? "ok" : "FAIL",
                range_ok ? "ok" : "FAIL", flow_ok ? "ok" : "missing", log_ok ? hw::logName() : "FAIL");
  if (!imu_ok) Serial.println("IMU failed: the vehicle will refuse to arm.");
}

void loop() {
  static uint32_t next_tick = micros();
  static uint32_t last_status = 0;

  // Radio: parse every byte as it arrives.
  while (Serial1.available()) {
    if (rc.push(static_cast<uint8_t>(Serial1.read()))) last_rc_us = micros();
  }

  // IMU: drain reports; predict altitude on each acceleration sample.
  bool new_att = false;
  static uint32_t last_acc_us = 0;
  if (hw::imuPoll(imu, new_att)) {
    const float dt = last_acc_us ? (imu.acc_us - last_acc_us) * 1e-6f : 0.0f;
    last_acc_us = imu.acc_us;
    if (dt > 0 && dt < 0.05f) est.predict(imu.lin_acc, dt);
  }
  if (new_att) est.updateAttitude(imu.att, imu.gyro);

  // Rangefinder at its own 50 Hz.
  float r = 0;
  if (range_ok && hw::rangeRead(r)) {
    last_range = r;
    last_range_us = micros();
    est.updateRange(r);
  }

  // Fixed-rate control step.
  if (static_cast<int32_t>(micros() - next_tick) >= 0) {
    next_tick += kPeriodUs;
    if (static_cast<int32_t>(micros() - next_tick) > static_cast<int32_t>(kPeriodUs)) {
      next_tick = micros() + kPeriodUs;  // fell badly behind (e.g. SD stall): resync
    }
    controlStep();
  }

  hw::logService();

  if (millis() - last_status > 100) {
    last_status = millis();
    if (Serial) printStatus();
    benchCommand();
  }
}
