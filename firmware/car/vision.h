// Both cameras: BLOB packets, frame pulses, throw detection and the landing-point fit
// (design doc 5.2, 5.4, 5.5). Taken from firmware/catcher; the difference is that the car moves,
// so each ray is put into world coordinates with the car's pose at its capture time (from the
// pose history in drive.h), and while armed every fit is sent to the drive as the goal.
// Runs in its own task on core 0 (design doc 5.7, cam_rx_task + fit_task in one).
#pragma once
#include "cameras.h"
#include "stereo_fit.h"

#define PIN_RX_A 35
#define PIN_TX_A 34
#define PIN_RX_B 41
#define PIN_TX_B 40
#define PIN_PULSE_A 33
#define PIN_PULSE_B 39
#define UART_BAUD 921600

#define QUIET_START_MS 300  // nothing seen this long before a throw can start
#define QUIET_END_MS 200    // nothing seen this long ends the throw
#define MAX_THROW_MS 1500
#define MIN_OBS 4           // and both cameras (design doc 5.2)
#define REACH_M 0.60f       // goals are kept within this distance of home
// Bench test before the bar exists: cameras flat, tilt 0 instead of the design's 40. Remove once
// the cameras are on their mounts.
#define BENCH_TILT_DEG 0.0f

enum : uint8_t { T_BLOB = 0x31, T_CAM_STATUS = 0x32 };

struct Cam {
  const char *name;
  HardwareSerial &uart;
  uint8_t rxPin, txPin, pulsePin;
  float deltaS;  // capture -> frame pulse
  volatile int64_t lastPulse;
  volatile uint32_t pulses;
  uint8_t buf[32];
  size_t n;
  uint32_t blobs, crcErrors, seqJumps, rxBytes, pulsesSeen;
  uint16_t lastFrameSeq;
  uint8_t camFps;
  bool alive;
  fit::Camera model;
  // last second, for the status page
  volatile uint16_t blobsPerS, pulsesPerS, errorsPerS;
};

static Cam cams[2] = {
  {"A", Serial1, PIN_RX_A, PIN_TX_A, PIN_PULSE_A, camcfg::DELTA_A_S},
  {"B", Serial2, PIN_RX_B, PIN_TX_B, PIN_PULSE_B, camcfg::DELTA_B_S},
};

static void IRAM_ATTR pulseA() { cams[0].lastPulse = esp_timer_get_time(); cams[0].pulses++; }
static void IRAM_ATTR pulseB() { cams[1].lastPulse = esp_timer_get_time(); cams[1].pulses++; }

static uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)*d++ << 8;
    for (int i = 0; i < 8; i++) crc = crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

// ---- shared with the main state machine (car.ino) ----
static volatile bool armed = false;        // set by G0 in CATCHING: fits become goals
static volatile bool goalFresh = false;    // a fit has set a new goal (cleared by G0)
static volatile bool throwEnded = false;   // a throw just ended (cleared by G0)
struct ThrowInfo {
  uint32_t no;
  int nObs, perCam[2];
  bool fitted;
  float xLand, yLand, tLand;  // m, s (from the first capture)
  bool clamped;               // the goal was pulled in to REACH_M
};
static volatile ThrowInfo lastThrow = {};
static portMUX_TYPE throwMux = portMUX_INITIALIZER_UNLOCKED;

// ---- the current throw ----
static fit::ParabolaFit pf;
static bool inThrow = false;
static int64_t throwStart = 0, lastSeen = 0;  // us
static uint32_t throwNo = 0;
static float rawU[fit::ParabolaFit::MAX_OBS], rawV[fit::ParabolaFit::MAX_OBS];
static fit::Result lastFit;
static bool lastClamped = false;

static void publishThrow() {
  ThrowInfo t = {};
  t.no = throwNo;
  t.nObs = pf.size();
  for (int i = 0; i < pf.size(); i++) t.perCam[pf.obs(i).cam]++;
  t.fitted = lastFit.ok;
  t.xLand = lastFit.xLand;
  t.yLand = lastFit.yLand;
  t.tLand = lastFit.tLand - lastFit.t0;
  t.clamped = lastClamped;
  portENTER_CRITICAL(&throwMux);
  memcpy((void *)&lastThrow, &t, sizeof t);
  portEXIT_CRITICAL(&throwMux);
}

// Clears the throw count and the last throw (the phone's reset). Called from loop(); the vision
// task only touches throwNo when a throw starts, so at worst the next throw is numbered 1 late.
static void resetThrows() {
  throwNo = 0;
  ThrowInfo t = {};
  portENTER_CRITICAL(&throwMux);
  memcpy((void *)&lastThrow, &t, sizeof t);
  portEXIT_CRITICAL(&throwMux);
}

static void endThrow(const char *why) {
  inThrow = false;
  publishThrow();
  Serial.printf("== throw %u ended (%s): %d observations, A %d B %d", throwNo, why, pf.size(),
                lastThrow.perCam[0], lastThrow.perCam[1]);
  if (lastFit.ok)
    Serial.printf(", last landing x %.1f y %.1f cm\n", lastFit.xLand * 100, lastFit.yLand * 100);
  else
    Serial.println(", no fit");
  for (int i = 0; i < pf.size(); i++) {
    const fit::Obs &o = pf.obs(i);
    Serial.printf("obs,%c,%.2f,%.2f,%.2f\n", 'A' + o.cam, o.t * 1000, rawU[i], rawV[i]);
  }
  throwEnded = true;
}

// Camera center and ray direction from the car frame into the world frame at pose p.
static void toWorld(const Pose &p, fit::Vec3 c, fit::Vec3 d, fit::Vec3 &cw, fit::Vec3 &dw) {
  float co = cosf(p.th), si = sinf(p.th);
  cw = {p.x + co * c.x - si * c.y, p.y + si * c.x + co * c.y, c.z};
  dw = {co * d.x - si * d.y, si * d.x + co * d.y, d.z};
}

static void onSeen(int ci, int64_t captureUs, float u, float v) {
  Cam &c = cams[ci];
  if (!inThrow) {
    if (captureUs - lastSeen < QUIET_START_MS * 1000LL && lastSeen) {
      lastSeen = captureUs;
      return;
    }
    inThrow = true;
    throwStart = captureUs;
    throwNo++;
    pf.clear();
    lastFit = {};
    lastClamped = false;
    Serial.printf("== throw %u started by camera %s\n", throwNo, c.name);
  }
  lastSeen = captureUs;
  float t = (captureUs - throwStart) / 1e6f;
  int i = pf.size();
  fit::Vec3 cw, dw;
  toWorld(poseAt(captureUs), c.model.c, fit::ray(c.model, u, v), cw, dw);
  fit::Obs o = {t, cw, dw, (uint8_t)ci};
  if (!pf.add(o)) return;
  rawU[i] = u;
  rawV[i] = v;
  if (pf.size() < MIN_OBS || pf.cameras() != 3) return;
  uint32_t t0 = micros();
  fit::Result r = pf.solve();
  uint32_t us = micros() - t0;
  if (!r.ok) return;
  lastFit = r;
  float gx = r.xLand, gy = r.yLand, d = sqrtf(gx * gx + gy * gy);
  lastClamped = d > REACH_M;
  if (lastClamped) { gx *= REACH_M / d; gy *= REACH_M / d; }
  if (armed) {
    setGoal(gx, gy);
    goalFresh = true;
  }
  publishThrow();
  Serial.printf("t %4.0f ms  n %2d  land x %6.1f y %6.1f cm at %4.0f ms  rms %4.1f mm  (%u us)%s%s\n",
                t * 1000, pf.size(), r.xLand * 100, r.yLand * 100, r.tLand * 1000, r.rmsMm, us,
                lastClamped ? "  (goal kept within reach)" : "", armed ? "" : "  (not armed)");
}

static void onBlob(int ci, const uint8_t *p) {
  Cam &c = cams[ci];
  uint16_t seq = p[0] | p[1] << 8;
  int16_t u16 = p[2] | p[3] << 8, v16 = p[4] | p[5] << 8;
  bool seen = p[8];
  if (c.alive && seq != (uint16_t)(c.lastFrameSeq + 1)) c.seqJumps++;
  c.lastFrameSeq = seq;
  c.blobs++;
  if (!seen) return;
  // The XIAO pulses, finds the blob and sends within about 7-9 ms (E06), well inside a frame,
  // so the last pulse before this packet is the frame it describes.
  noInterrupts();
  int64_t pulse = c.lastPulse;
  interrupts();
  onSeen(ci, pulse - (int64_t)(c.deltaS * 1e6f), u16 / 16.0f, v16 / 16.0f);
}

static void readCam(int ci) {
  Cam &c = cams[ci];
  while (c.uart.available()) {
    uint8_t b = c.uart.read();
    c.rxBytes++;
    if ((c.n == 0 && b != 0xA5) || (c.n == 1 && b != 0x5A)) { c.n = 0; continue; }
    c.buf[c.n++] = b;
    if (c.n >= 3 && c.buf[2] > sizeof c.buf - 7) { c.n = 0; continue; }
    if (c.n < 3 || c.n < (size_t)c.buf[2] + 7) continue;
    uint8_t len = c.buf[2], type = c.buf[3];
    uint16_t crc = c.buf[5 + len] | c.buf[6 + len] << 8;
    c.n = 0;
    if (crc != crc16(c.buf + 2, len + 3)) { c.crcErrors++; continue; }
    if (type == T_BLOB && len == 9) onBlob(ci, c.buf + 5);
    else if (type == T_CAM_STATUS && len == 4) c.camFps = c.buf[5];
  }
}

static void visionTask(void *) {
  int64_t lastStat = 0;
  for (;;) {
    readCam(0);
    readCam(1);
    int64_t now = esp_timer_get_time();
    if (inThrow) {
      if (now - lastSeen > (QUIET_END_MS + 30) * 1000LL) endThrow("nothing seen");
      else if (now - throwStart > MAX_THROW_MS * 1000LL) endThrow("time");
    }
    // once a second: camera health, printed only when something is off or changed
    if (now - lastStat >= 1000000) {
      lastStat = now;
      for (Cam &c : cams) {
        bool wasAlive = c.alive;
        c.alive = c.blobs > 0;
        uint32_t pulses = c.pulses - c.pulsesSeen;
        c.pulsesSeen = c.pulses;
        c.blobsPerS = c.blobs;
        c.pulsesPerS = pulses;
        c.errorsPerS = c.crcErrors + c.seqJumps;
        if (c.alive != wasAlive)
          Serial.printf("camera %s %s\n", c.name, c.alive ? "connected" : "lost");
        // bytes or pulses with no good BLOB point at the TX wire, not the XIAO (12-02)
        if (c.crcErrors || c.seqJumps || (!c.alive && (c.rxBytes || pulses)))
          Serial.printf("camera %s: %u bytes, %u BLOBs, %u pulses, %u CRC errors, %u frame jumps, "
                        "cam %u fps\n", c.name, c.rxBytes, c.blobs, pulses, c.crcErrors, c.seqJumps,
                        c.camFps);
        c.blobs = c.crcErrors = c.seqJumps = c.rxBytes = 0;
      }
    }
    vTaskDelay(1);
  }
}

static void visionSetup() {
#ifdef BENCH_TILT_DEG
  cams[0].model = camcfg::cameraA(BENCH_TILT_DEG);
  cams[1].model = camcfg::cameraB(BENCH_TILT_DEG);
#else
  cams[0].model = camcfg::cameraA();
  cams[1].model = camcfg::cameraB();
#endif
  for (Cam &c : cams) {
    c.uart.setRxBufferSize(1024);
    c.uart.begin(UART_BAUD, SERIAL_8N1, c.rxPin, c.txPin);
    c.uart.setRxTimeout(1);
    pinMode(c.pulsePin, INPUT);
  }
  attachInterrupt(PIN_PULSE_A, pulseA, RISING);
  attachInterrupt(PIN_PULSE_B, pulseB, RISING);
  xTaskCreatePinnedToCore(visionTask, "vision", 8192, nullptr, 5, nullptr, 0);
}
