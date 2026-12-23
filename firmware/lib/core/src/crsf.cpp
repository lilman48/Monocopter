#include "crsf.h"

namespace mono {

namespace {
constexpr uint8_t kAddrFlightController = 0xC8;
constexpr uint8_t kAddrSync = 0xEE;  // some receivers use the TX module address
constexpr uint8_t kTypeLinkStats = 0x14;
constexpr uint8_t kTypeRcChannels = 0x16;
}  // namespace

uint8_t crc8DvbS2(const uint8_t* data, int len) {
  uint8_t crc = 0;
  for (int i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
  }
  return crc;
}

float CrsfParser::norm(int ch) const {
  float v = (static_cast<float>(ch_[ch]) - 992.0f) / 819.0f;
  return v < -1.0f ? -1.0f : (v > 1.0f ? 1.0f : v);
}

bool CrsfParser::push(uint8_t byte) {
  last_was_rc_ = false;
  if (pos_ == 0) {
    if (byte == kAddrFlightController || byte == kAddrSync) buf_[pos_++] = byte;
    return false;
  }
  if (pos_ == 1) {
    // Length counts type + payload + crc.
    if (byte < 2 || byte > kMaxFrame - 2) {
      pos_ = 0;
      ++bad_;
      return false;
    }
    need_ = byte + 2;
    buf_[pos_++] = byte;
    return false;
  }
  buf_[pos_++] = byte;
  if (pos_ < need_) return false;
  pos_ = 0;
  const int len = buf_[1];
  if (crc8DvbS2(&buf_[2], len - 1) != buf_[need_ - 1]) {
    ++bad_;
    return false;
  }
  ++good_;
  decode();
  return last_was_rc_;
}

void CrsfParser::decode() {
  const uint8_t type = buf_[2];
  const uint8_t* p = &buf_[3];
  if (type == kTypeRcChannels && buf_[1] == 24) {
    // 16 channels x 11 bits, little-endian bit packing.
    uint32_t acc = 0;
    int bits = 0, ch = 0;
    for (int i = 0; i < 22 && ch < kChannels; ++i) {
      acc |= static_cast<uint32_t>(p[i]) << bits;
      bits += 8;
      while (bits >= 11 && ch < kChannels) {
        ch_[ch++] = acc & 0x7FF;
        acc >>= 11;
        bits -= 11;
      }
    }
    last_was_rc_ = true;
  } else if (type == kTypeLinkStats) {
    rssi_ = -static_cast<int8_t>(p[0]);  // uplink RSSI antenna 1, sent as positive dBm
    stats_seen_ = true;
    lq_ = p[2];                           // uplink link quality, %
  }
}

}  // namespace mono
