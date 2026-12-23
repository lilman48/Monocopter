#include <SD.h>

#include "hw.h"

namespace hw {

static File file;
static bool ok = false;
static char name[16] = "none";

// Ring buffer between the control loop (producer) and the SD card (consumer).
static constexpr size_t kBuf = 32768;
static uint8_t buf[kBuf];
static size_t head = 0, tail = 0;
static uint32_t dropped = 0;

bool logBegin() {
  if (!SD.begin(BUILTIN_SDCARD)) return false;
  for (int n = 1; n < 10000; ++n) {
    snprintf(name, sizeof(name), "LOG%05d.BIN", n);
    if (!SD.exists(name)) break;
  }
  file = SD.open(name, FILE_WRITE);
  ok = static_cast<bool>(file);
  return ok;
}

const char* logName() { return name; }

void logAppend(const void* data, size_t n) {
  if (!ok) return;
  const size_t used = (head - tail + kBuf) % kBuf;
  if (used + n >= kBuf) {
    ++dropped;
    return;
  }
  const uint8_t* p = static_cast<const uint8_t*>(data);
  for (size_t i = 0; i < n; ++i) {
    buf[head] = p[i];
    head = (head + 1) % kBuf;
  }
}

void logService() {
  if (!ok) return;
  static uint32_t last_flush = 0;
  const size_t used = (head - tail + kBuf) % kBuf;
  // Writing while the card is busy blocks for up to a few hundred ms, which
  // would stall the 200 Hz control loop. The 32 KB buffer holds about 2.4 s
  // of log, so skip this pass and try again next loop.
  if (SD.sdfs.card()->isBusy()) return;
  if (used >= 512) {
    uint8_t block[512];
    for (size_t i = 0; i < 512; ++i) {
      block[i] = buf[tail];
      tail = (tail + 1) % kBuf;
    }
    file.write(block, 512);
  }
  if (millis() - last_flush > 2000) {  // limits data lost if the battery is pulled
    file.flush();
    last_flush = millis();
  }
}

}  // namespace hw
