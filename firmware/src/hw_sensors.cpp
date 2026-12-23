#include <Bitcraze_PMW3901.h>
#include <VL53L1X.h>
#include <Wire.h>
#include <math.h>

#include "config.h"
#include "hw.h"

namespace hw {

// ---- VL53L1X -------------------------------------------------------------
static VL53L1X range;

bool rangeBegin() {
  Wire1.begin();
  Wire1.setClock(400000);
  range.setBus(&Wire1);
  range.setTimeout(50);
  if (!range.init()) return false;
  range.setDistanceMode(VL53L1X::Short);       // best below ~1.3 m, works to ~2 m
  range.setMeasurementTimingBudget(20000);     // 20 ms
  range.startContinuous(20);                   // 50 Hz
  return true;
}

bool rangeRead(float& range_m) {
  if (!range.dataReady()) return false;
  const uint16_t mm = range.read(false);
  if (range.ranging_data.range_status != VL53L1X::RangeValid) return false;
  range_m = mm * 0.001f;
  return true;
}

// ---- PMW3901 ---------------------------------------------------------------
static Bitcraze_PMW3901 flow(cfg::PIN_FLOW_CS);

bool flowBegin() { return flow.begin(); }

void flowRead(float& body_dx, float& body_dy) {
  int16_t dx = 0, dy = 0;
  flow.readMotionCount(&dx, &dy);
  // The sensor sits on leg 1, turned FLOW_YAW_DEG about body z.
  static const float c = cosf(cfg::FLOW_YAW_DEG * DEG_TO_RAD);
  static const float s = sinf(cfg::FLOW_YAW_DEG * DEG_TO_RAD);
  body_dx = c * dx - s * dy;
  body_dy = s * dx + c * dy;
}

// ---- Battery ---------------------------------------------------------------
float batteryVolts() {
  static float filt = 0;
  const float v = analogRead(cfg::PIN_VBAT) * (3.3f / 4095.0f) * cfg::VBAT_DIVIDER;
  filt = (filt == 0) ? v : filt + 0.05f * (v - filt);
  return filt;
}

}  // namespace hw
