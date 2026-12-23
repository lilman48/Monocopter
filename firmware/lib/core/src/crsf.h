// Parser for the CRSF protocol spoken by ExpressLRS / Crossfire receivers.
// Feed it bytes from the UART; it reports RC channel frames and link stats.
#pragma once

#include <stdint.h>

namespace mono {

uint8_t crc8DvbS2(const uint8_t* data, int len);

class CrsfParser {
 public:
  static constexpr int kChannels = 16;
  static constexpr int kMaxFrame = 64;

  // Returns true when this byte completed a valid RC-channels frame.
  bool push(uint8_t byte);

  // Raw 11-bit channel values (172..1811, centre 992).
  uint16_t raw(int ch) const { return ch_[ch]; }
  // Channel scaled to -1..+1.
  float norm(int ch) const;
  // Channel scaled to 0..1 (for the throttle stick).
  float unit(int ch) const { return 0.5f * (norm(ch) + 1.0f); }

  uint8_t linkQuality() const { return lq_; }
  // True once the receiver has sent at least one link-statistics frame.
  bool hasLinkStats() const { return stats_seen_; }
  int8_t rssiDbm() const { return rssi_; }
  uint32_t goodFrames() const { return good_; }
  uint32_t badFrames() const { return bad_; }

 private:
  void decode();

  uint8_t buf_[kMaxFrame];
  int pos_ = 0;
  int need_ = 0;
  uint16_t ch_[kChannels] = {};
  uint8_t lq_ = 0;
  bool stats_seen_ = false;
  int8_t rssi_ = 0;
  uint32_t good_ = 0, bad_ = 0;
  bool last_was_rc_ = false;
};

}  // namespace mono
