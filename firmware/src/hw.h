// Hardware layer: thin wrappers around the Teensy and the sensor libraries.
// Everything that decides anything lives in lib/core (tested on a PC);
// these files only move bytes and pulses.
#pragma once

#include <Arduino.h>

#include "flight_math.h"

namespace hw {

// ---- IMU: BNO085 over I2C ---------------------------------------------------
struct ImuSample {
  mono::Euler att;          // body attitude (mount rotation applied)
  float gyro[3] = {0, 0, 0};    // body rates, rad/s
  float lin_acc[3] = {0, 0, 0}; // body linear acceleration (gravity removed), m/s^2
  uint32_t att_us = 0;      // micros() of the last rotation-vector report
  uint32_t acc_us = 0;      // micros() of the last linear-acceleration report
};

bool imuBegin();
// Drain all pending reports. Returns true if a new linear-acceleration sample
// arrived (the estimator predicts on it).
bool imuPoll(ImuSample& s, bool& new_attitude);

// ---- Laser rangefinder: VL53L1X on Wire1 -----------------------------------
bool rangeBegin();
bool rangeRead(float& range_m);  // true when a new, valid reading is ready

// ---- Optical flow: PMW3901 on SPI ----------------------------------------
bool flowBegin();
void flowRead(float& body_dx, float& body_dy);  // counts since last call, body axes

// ---- Actuators ---------------------------------------------------------------
void servosBegin();
void servoWriteMicros(int i, float us);
void dshotBegin();
void dshotWrite(uint16_t value_upper, uint16_t value_lower);  // 0 = stop, 48..2047

// ---- Battery --------------------------------------------------------------
float batteryVolts();

// ---- SD-card log ----------------------------------------------------------
bool logBegin();
void logAppend(const void* data, size_t n);
void logService();  // call often: writes buffered data in 512-byte blocks
const char* logName();

}  // namespace hw
