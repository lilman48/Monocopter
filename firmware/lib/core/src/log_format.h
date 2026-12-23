// Binary flight log record, written to the Teensy's microSD card at 100 Hz.
// tools/decode_log.py reads exactly this layout; bump kLogVersion whenever
// it changes.
#pragma once

#include <stdint.h>

namespace mono {

constexpr uint16_t kLogMagic = 0x4D43;  // "MC"
constexpr uint8_t kLogVersion = 1;

#pragma pack(push, 1)
struct LogRecord {
  uint16_t magic;
  uint8_t version;
  uint8_t state;        // FlightState
  uint8_t mode;         // FlightMode
  uint8_t stop_reason;  // StopReason
  uint8_t rc_lq;        // link quality %
  uint8_t flags;        // bit0 range valid, bit1 flow valid, bit2 rc ok
  uint32_t t_us;
  float x[13];          // estimated state, sim order
  float u[5];           // vane angles (rad), omega command (rad/s)
  float sp[4];          // setpoint x, y, z, yaw
  float range_m;
  float vbat;
  float throttle;       // motor throttle actually sent, 0..1
  float sticks[4];      // roll, pitch, throttle, yaw (normalised)
  uint16_t loop_us;     // time the last control step took
  uint16_t crc;         // CRC-16/CCITT over every byte before this field
};
#pragma pack(pop)

static_assert(sizeof(LogRecord) == 12 + 4 * (13 + 5 + 4 + 3 + 4) + 4,
              "LogRecord layout changed: update tools/decode_log.py");

inline uint16_t crc16Ccitt(const uint8_t* data, int len) {
  uint16_t crc = 0xFFFF;
  for (int i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

inline void sealRecord(LogRecord& r) {
  r.magic = kLogMagic;
  r.version = kLogVersion;
  r.crc = crc16Ccitt(reinterpret_cast<const uint8_t*>(&r), sizeof(LogRecord) - 2);
}

}  // namespace mono
