// ESP32-S3-DevKitM-1: receive both cameras' BLOBs, turn them into rays and predict where a throw
// lands (design doc 5.2, 5.5). No motors yet: the car is taken as standing at the origin.
// Board: ESP32S3 Dev Module. Serial monitor 115200.
//
// Wiring as latency_test (design doc 4.5, changed 12-02 so the wires do not cross): camera A UART
// RX 35 / TX 34, pulse 33; camera B UART RX 41 / TX 40, pulse 39; GND shared. XIAOs run trash_detect with its defaults ('v' and 'b' on,
// so only moving objects are reported) and the Wi-Fi view off ('i').
//
// A throw starts at the first "seen" BLOB after 0.3 s with nothing seen, and ends when neither
// camera has seen anything for 0.2 s or 1.5 s have passed. From the time both cameras have
// reported and there are 4 observations, every new one refits and prints the landing point
// (cm, world: origin at the bin center at rim height, x toward the thrower, y left), and the
// fitted p0, v0 (m, m/s, at the throw's first capture) for tools/catch_view.py.
// At the end it prints every observation as "obs,cam,t_ms,u,v" lines, which can be replayed on
// the desktop with test/fit_test.cpp.
//
// The camera poses in cameras.h are the design's nominal mounting until the stereo calibration,
// so the printed landing points are only rough until then.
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
// Bench test before the bar exists (11-11): both XIAOs flat on the desk, 30 cm apart, facing the
// thrower, so tilt 0 instead of the design's 40. Remove once the bar is on.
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

// ---- the current throw ----

static fit::ParabolaFit pf;
static bool inThrow = false;
static int64_t throwStart = 0, lastSeen = 0;  // us
static uint32_t throwNo = 0;
static float rawU[fit::ParabolaFit::MAX_OBS], rawV[fit::ParabolaFit::MAX_OBS];
static fit::Result lastFit;

static void endThrow(const char *why) {
  inThrow = false;
  int perCam[2] = {};
  for (int i = 0; i < pf.size(); i++) perCam[pf.obs(i).cam]++;
  Serial.printf("== throw %u ended (%s): %d observations, A %d B %d", throwNo, why, pf.size(),
                perCam[0], perCam[1]);
  if (lastFit.ok)
    Serial.printf(", last landing x %.1f y %.1f cm\n", lastFit.xLand * 100, lastFit.yLand * 100);
  else
    Serial.println(", no fit");
  for (int i = 0; i < pf.size(); i++) {
    const fit::Obs &o = pf.obs(i);
    Serial.printf("obs,%c,%.2f,%.2f,%.2f\n", 'A' + o.cam, o.t * 1000, rawU[i], rawV[i]);
  }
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
    Serial.printf("== throw %u started by camera %s\n", throwNo, c.name);
  }
  lastSeen = captureUs;
  float t = (captureUs - throwStart) / 1e6f;
  int i = pf.size();
  fit::Obs o = {t, c.model.c, fit::ray(c.model, u, v), (uint8_t)ci};
  if (!pf.add(o)) return;
  rawU[i] = u;
  rawV[i] = v;
  if (pf.size() < MIN_OBS || pf.cameras() != 3) return;
  uint32_t t0 = micros();
  fit::Result r = pf.solve();
  uint32_t us = micros() - t0;
  if (!r.ok) return;
  lastFit = r;
  Serial.printf("t %4.0f ms  n %2d  land x %6.1f y %6.1f cm at %4.0f ms  rms %4.1f mm  (%u us)"
                "  p0 %.3f %.3f %.3f v0 %.3f %.3f %.3f\n",
                t * 1000, pf.size(), r.xLand * 100, r.yLand * 100, r.tLand * 1000, r.rmsMm, us,
                r.p0.x, r.p0.y, r.p0.z, r.v0.x, r.v0.y, r.v0.z);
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
  onSeen(ci, pulse - (int64_t)(c.deltaS * 1e6f), camcfg::unmirrorU(u16 / 16.0f), v16 / 16.0f);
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

void setup() {
  Serial.begin(115200);
  Serial.setTxBufferSize(4096);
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
  delay(500);
  Serial.printf("catcher: camera A UART 35/34 pulse 33, B UART 41/40 pulse 39; "
                "nominal camera poses (no stereo calibration yet), tilt %.0f deg\n",
#ifdef BENCH_TILT_DEG
                BENCH_TILT_DEG);
#else
                camcfg::TILT_DEG);
#endif
}

void loop() {
  readCam(0);
  readCam(1);
  int64_t now = esp_timer_get_time();
  if (inThrow) {
    if (now - lastSeen > (QUIET_END_MS + 30) * 1000LL) endThrow("nothing seen");
    else if (now - throwStart > MAX_THROW_MS * 1000LL) endThrow("time");
  }

  // once a second: camera health, only when something is off or changed
  static int64_t lastStat = 0;
  if (now - lastStat >= 1000000) {
    lastStat = now;
    for (Cam &c : cams) {
      bool wasAlive = c.alive;
      c.alive = c.blobs > 0;
      if (c.alive != wasAlive)
        Serial.printf("camera %s %s\n", c.name, c.alive ? "connected" : "lost");
      // also when not alive: bytes arriving with no good BLOB point at the link, not the XIAO
      // frame pulses come on their own wire, so they show whether the XIAO runs when no data does
      uint32_t pulses = c.pulses - c.pulsesSeen;
      c.pulsesSeen = c.pulses;
      if (c.crcErrors || c.seqJumps || (!c.alive && (c.rxBytes || pulses)))
        Serial.printf("camera %s: %u bytes, %u BLOBs, %u pulses, %u CRC errors, %u frame jumps, "
                      "cam %u fps\n", c.name, c.rxBytes, c.blobs, pulses, c.crcErrors, c.seqJumps,
                      c.camFps);
      c.blobs = c.crcErrors = c.seqJumps = c.rxBytes = 0;
    }
  }
}
