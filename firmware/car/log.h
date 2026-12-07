// Serial output that can also be read over Wi-Fi (12-07). With the board on the car a laptop on
// the same network reads it from /l?from=N (web.h) instead of a USB cable. Everything printed with
// Log goes to Serial as before and into a ring buffer; /l answers the bytes after N and, in the
// header X-Next, the N to ask for next time. The vision task (core 0) and loop (core 1) both
// print, so the buffer is guarded by a spinlock.
#pragma once
#include <Arduino.h>

#define LOG_RING 16384  // bytes kept; a 'm' move log is about 3 kB

class LogTee : public Print {
 public:
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *p, size_t n) override {
    Serial.write(p, n);
    portENTER_CRITICAL(&mux);
    for (size_t k = 0; k < n; k++) ring[(total + k) % LOG_RING] = p[k];
    total += n;
    portEXIT_CRITICAL(&mux);
    return n;
  }
  // Bytes from position `from` on (positions count every byte since power-up). Returns the next
  // position; if `from` was already overwritten, starts at the oldest byte still kept.
  uint32_t readFrom(uint32_t from, String &out) {
    portENTER_CRITICAL(&mux);
    uint32_t end = total, start = end > LOG_RING ? end - LOG_RING : 0;
    portEXIT_CRITICAL(&mux);
    if (from < start || from > end) from = start;
    out = "";
    out.reserve(end - from);
    // Copy outside the lock; bytes being overwritten meanwhile are at most a little garbled.
    for (uint32_t k = from; k < end; k++) out += (char)ring[k % LOG_RING];
    return end;
  }

 private:
  uint8_t ring[LOG_RING];
  volatile uint32_t total = 0;
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
};

static LogTee Log;
