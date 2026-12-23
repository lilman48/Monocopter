#include <Adafruit_BNO08x.h>
#include <Wire.h>

#include "config.h"
#include "hw.h"

namespace hw {

static Adafruit_BNO08x bno(cfg::PIN_IMU_RESET);
static sh2_SensorValue_t ev;

static bool enableReports() {
  return bno.enableReport(SH2_GAME_ROTATION_VECTOR, cfg::IMU_REPORT_US) &&
         bno.enableReport(SH2_GYROSCOPE_CALIBRATED, cfg::IMU_REPORT_US) &&
         bno.enableReport(SH2_LINEAR_ACCELERATION, cfg::IMU_ACCEL_REPORT_US);
}

bool imuBegin() {
  Wire.begin();
  Wire.setClock(400000);
  if (!bno.begin_I2C(BNO08x_I2CADDR_DEFAULT, &Wire)) return false;
  return enableReports();
}

bool imuPoll(ImuSample& s, bool& new_attitude) {
  new_attitude = false;
  bool new_acc = false;
  if (bno.wasReset()) enableReports();  // the chip resets itself after some faults
  float v[3], out[3];
  while (bno.getSensorEvent(&ev)) {
    switch (ev.sensorId) {
      case SH2_GAME_ROTATION_VECTOR: {
        mono::Quat q;
        q.w = ev.un.gameRotationVector.real;
        q.x = ev.un.gameRotationVector.i;
        q.y = ev.un.gameRotationVector.j;
        q.z = ev.un.gameRotationVector.k;
        s.att = mono::imuToBodyEuler(q, cfg::IMU_TO_BODY);
        s.att_us = micros();
        new_attitude = true;
        break;
      }
      case SH2_GYROSCOPE_CALIBRATED:
        v[0] = ev.un.gyroscope.x;
        v[1] = ev.un.gyroscope.y;
        v[2] = ev.un.gyroscope.z;
        mono::rotate3(cfg::IMU_TO_BODY, v, out);
        for (int i = 0; i < 3; ++i) s.gyro[i] = out[i];
        break;
      case SH2_LINEAR_ACCELERATION:
        v[0] = ev.un.linearAcceleration.x;
        v[1] = ev.un.linearAcceleration.y;
        v[2] = ev.un.linearAcceleration.z;
        mono::rotate3(cfg::IMU_TO_BODY, v, out);
        for (int i = 0; i < 3; ++i) s.lin_acc[i] = out[i];
        s.acc_us = micros();
        new_acc = true;
        break;
      default:
        break;
    }
  }
  return new_acc;
}

}  // namespace hw
