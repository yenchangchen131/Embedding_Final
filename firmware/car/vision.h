// Both cameras: BLOB packets, frame pulses, and Grafcet2, which predicts the landing point
// (IDEF0 A2; design doc 5.2, 5.4, 5.5, 6.2). Taken from firmware/catcher; the difference is that
// the car moves, so each ray is put into world coordinates with the car's pose at its capture time
// (from the pose history in drive.h), and while G0 is in step 2 every fit is sent to the drive as
// the goal. Runs in its own task on core 0 (design doc 5.7, cam_rx_task + fit_task in one).
// Since 12-08 the throw logic is Grafcet2 in the chapter 4 form (steps 20-24, see below).
#pragma once
#include "steps.h"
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
#define MIN_OBS 8           // and both cameras (design doc 5.2; 4 until 12-09, when the first
                            // fits jumped 15 cm sideways and the car set off the wrong way)
#define MIN_PER_CAM 4       // (2 until 12-09) each camera needs this many before a fit (12-02: one stray point
                            // from one camera gave landings 22 m away)
#define REACH_M 0.60f       // goals are kept within this distance of home
#define IGNORE_M 1.00f      // fits landing farther than this are not used as goals: with the
                            // wrong camera model they were all behind the car and got pulled in
                            // to REACH_M, so the car always backed off 60 cm (12-02)
// Bench test before the mounts existed: cameras flat, tilt 0 instead of the design's 40. Off since
// 12-03 (the cameras are on their mounts, tilted up); the positions in cameras.h are still the
// design's until they are measured.
// #define BENCH_TILT_DEG 0.0f

enum : uint8_t { T_BLOB = 0x31, T_CAM_STATUS = 0x32, T_TEXT = 0x33, T_SET_DETECT = 0x42,
                 T_CMD = 0x43 };
#define TEXT_MAX 64  // longest CMD / TEXT payload (trash_detect)
#define LOOK_MS 60000  // the 'L' check's detection change lasts this long (see lookCheck)

struct Cam {
  const char *name;
  HardwareSerial &uart;
  uint8_t rxPin, txPin, pulsePin;
  float deltaS;  // capture -> frame pulse
  volatile int64_t lastPulse;
  volatile uint32_t pulses;
  uint8_t buf[TEXT_MAX + 7];
  size_t n;
  char text[TEXT_MAX * 2 + 1];  // the XIAO's reply, printed a line at a time
  size_t textN;
  uint32_t blobs, crcErrors, seqJumps, rxBytes, pulsesSeen;
  uint16_t lastFrameSeq;
  uint8_t camFps;
  volatile uint8_t camGain, camY, camAe;  // from CAM_STATUS since 12-09; camAe 255: not sent
  bool alive;
  volatile float lastU, lastV;     // last ball seen, for the 'L' check
  volatile int64_t lastSeenUs;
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

// ---- shared with G0 and Grafcet3 (car.ino) ----
static volatile bool goalFresh = false;    // Grafcet2 has set a new goal (cleared by Grafcet3)
struct ThrowInfo {
  uint32_t no;
  int nObs, perCam[2];
  bool fitted;
  float xLand, yLand, tLand;  // m, s (from the first capture)
  bool clamped;               // the goal was pulled in to REACH_M
  bool ignored;               // landing beyond IGNORE_M, not used as a goal
};
static volatile ThrowInfo lastThrow = {};
static portMUX_TYPE throwMux = portMUX_INITIALIZER_UNLOCKED;

// ---- the current throw (Grafcet2's data) ----
static fit::ParabolaFit pf;
static int64_t throwStart = 0, lastSeen = 0;  // us
static uint32_t throwNo = 0;
static float rawU[fit::ParabolaFit::MAX_OBS], rawV[fit::ParabolaFit::MAX_OBS];
static fit::Result lastFit;
static bool lastClamped = false, lastIgnored = false;
static int perCam[2];

// One observation handed from the receiving code to Grafcet2: the event its conditions wait for.
static bool obsNew = false;     // an observation is waiting
static bool obsQuiet = false;   // nothing was seen for QUIET_START_MS before it
static int obsCam;
static int64_t obsUs;           // capture time, us
static float obsU, obsV;        // px, mirror undone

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
  t.ignored = lastIgnored;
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

// Camera center and ray direction from the car frame into the world frame at pose p.
static void toWorld(const Pose &p, fit::Vec3 c, fit::Vec3 d, fit::Vec3 &cw, fit::Vec3 &dw) {
  float co = cosf(p.th), si = sinf(p.th);
  cw = {p.x + co * c.x - si * c.y, p.y + si * c.x + co * c.y, c.z};
  dw = {co * d.x - si * d.y, si * d.x + co * d.y, d.z};
}

// ---- Grafcet2's actions: the datapath of IDEF0 A2 (A21 is a21CaptureTime() further down) ----

// Step 21 starts: a new throw from this observation on.
static void startThrow() {
  throwStart = obsUs;
  throwNo++;
  pf.clear();
  lastFit = {};
  lastClamped = lastIgnored = false;
  perCam[0] = perCam[1] = 0;
  Log.printf("== throw %u started by camera %s\n", throwNo, cams[obsCam].name);
}

// A22: the observation as a ray in world coordinates, with the car's pose at its capture time.
// False when the fit is full (MAX_OBS), as before 12-08.
static bool a22AddRay() {
  Cam &c = cams[obsCam];
  float t = (obsUs - throwStart) / 1e6f;
  int i = pf.size();
  fit::Vec3 cw, dw;
  toWorld(poseAt(obsUs), c.model.c, fit::ray(c.model, obsU, obsV), cw, dw);
  fit::Obs o = {t, cw, dw, (uint8_t)obsCam};
  if (!pf.add(o)) return false;
  rawU[i] = obsU;
  rawV[i] = obsV;
  perCam[obsCam]++;
  return true;
}

// A24: the landing point becomes the goal, kept within REACH_M of home; farther than IGNORE_M
// it is not used.
static void a24SetGoal(const fit::Result &r, uint32_t us) {
  float gx = r.xLand, gy = r.yLand, d = sqrtf(gx * gx + gy * gy);
  lastIgnored = d > IGNORE_M;
  lastClamped = !lastIgnored && d > REACH_M;
  if (lastClamped) { gx *= REACH_M / d; gy *= REACH_M / d; }
  if (!lastIgnored) {
    setGoal(gx, gy);
    goalFresh = true;
  }
  publishThrow();
  Log.printf("t %4.0f ms  n %2d  land x %6.1f y %6.1f cm at %4.0f ms  rms %4.1f mm  (%u us)%s\n",
                (obsUs - throwStart) / 1000.0f, pf.size(), r.xLand * 100, r.yLand * 100,
                r.tLand * 1000, r.rmsMm, us,
                lastIgnored ? "  (too far, ignored)" : lastClamped ? "  (goal kept within reach)" : "");
}

// A23: fit the trajectory to all the rays so far; on a fit, A24.
static void a23Fit() {
  uint32_t t0 = micros();
  fit::Result r = pf.solve();
  uint32_t us = micros() - t0;
  if (!r.ok) return;
  lastFit = r;
  a24SetGoal(r, us);
}

// Step 23 starts: the throw is over; publish it and print every observation.
static void recordThrow() {
  publishThrow();
  bool timeUp = esp_timer_get_time() - throwStart > MAX_THROW_MS * 1000LL;
  Log.printf("== throw %u ended (%s): %d observations, A %d B %d", throwNo,
                timeUp ? "time" : "nothing seen", pf.size(), perCam[0], perCam[1]);
  if (lastFit.ok)
    Log.printf(", last landing x %.1f y %.1f cm\n", lastFit.xLand * 100, lastFit.yLand * 100);
  else
    Log.println(", no fit");
  for (int i = 0; i < pf.size(); i++) {
    const fit::Obs &o = pf.obs(i);
    Log.printf("obs,%c,%.2f,%.2f,%.2f\n", 'A' + o.cam, o.t * 1000, rawU[i], rawV[i]);
  }
}

// ---- Grafcet2's conditions (datapath) ----
// The throw is over: nothing seen for QUIET_END_MS (plus a frame of slack), or MAX_THROW_MS since
// the first observation.
static bool throwOver() {
  int64_t now = esp_timer_get_time();
  return now - lastSeen > (QUIET_END_MS + 30) * 1000LL || now - throwStart > MAX_THROW_MS * 1000LL;
}

static bool enoughRays() {
  return pf.size() >= MIN_OBS && perCam[0] >= MIN_PER_CAM && perCam[1] >= MIN_PER_CAM;
}

static bool fitOk() { return lastFit.ok; }

#include "g2.h"

// One observation (a BLOB with the object seen): note whether it follows a quiet spell, then run
// Grafcet2 on it.
static void onSeen(int ci, int64_t captureUs, float u, float v) {
  obsQuiet = !lastSeen || captureUs - lastSeen >= QUIET_START_MS * 1000LL;
  lastSeen = captureUs;
  obsCam = ci;
  obsUs = captureUs;
  obsU = u;
  obsV = v;
  obsNew = true;
  grafcet2();
  obsNew = false;
}

// A21: capture time of the frame a BLOB describes. The XIAO pulses, finds the blob and sends
// within about 7-9 ms (E06), well inside a frame, so the last pulse before the packet is its
// frame; the capture was deltaS (E06) before that pulse.
static int64_t a21CaptureTime(Cam &c) {
  noInterrupts();
  int64_t pulse = c.lastPulse;
  interrupts();
  return pulse - (int64_t)(c.deltaS * 1e6f);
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
  float u = camcfg::unmirrorU(u16 / 16.0f);
  c.lastU = u;
  c.lastV = v16 / 16.0f;
  c.lastSeenUs = esp_timer_get_time();
  onSeen(ci, a21CaptureTime(c), u, v16 / 16.0f);
}

// Reply of a command sent with sendCamCommand(), printed as "XIAO A: ..." line by line.
static void onText(Cam &c, const uint8_t *p, size_t len) {
  for (size_t k = 0; k < len; k++) {
    if (p[k] != '\n' && c.textN < sizeof c.text - 1) { c.text[c.textN++] = p[k]; continue; }
    c.text[c.textN] = 0;
    Log.printf("XIAO %s: %s\n", c.name, c.text);
    c.textN = 0;
    if (p[k] != '\n') c.text[c.textN++] = p[k];
  }
}

// A trash_detect command as text (12-07): 'A e 150 12' on the phone sends 'e 150 12' to XIAO A.
// mask: 1 A, 2 B, 3 both. The reply comes back as TEXT within about 1.5 s.
static String sendCamCommand(int mask, String text) {
  text.trim();
  if (!text.length()) return "沒有指令";
  if (text.length() > TEXT_MAX) return "指令太長";
  static uint8_t seq = 0;
  uint8_t pkt[TEXT_MAX + 7], len = text.length();
  pkt[0] = 0xA5; pkt[1] = 0x5A; pkt[2] = len; pkt[3] = T_CMD; pkt[4] = seq++;
  memcpy(pkt + 5, text.c_str(), len);
  uint16_t crc = crc16(pkt + 2, len + 3);
  pkt[5 + len] = crc & 0xFF;
  pkt[6 + len] = crc >> 8;
  for (int i = 0; i < 2; i++)
    if (mask & (1 << i)) cams[i].uart.write(pkt, len + 7);
  return String("已送給 ") + (mask == 3 ? "A、B" : mask == 1 ? "A" : "B") + "：" + text;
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
    else if (type == T_CAM_STATUS && len >= 4) {
      c.camFps = c.buf[5];
      if (len >= 7) { c.camGain = c.buf[9]; c.camY = c.buf[10]; c.camAe = c.buf[11]; }
    }
    else if (type == T_TEXT) onText(c, c.buf + 5, len);
  }
}

static void visionTask(void *) {
  int64_t lastStat = 0;
  for (;;) {
    readCam(0);   // each observation runs Grafcet2 once (onSeen)
    readCam(1);
    grafcet2();   // and once per pass, for the time-outs and the hand-over with G0
    int64_t now = esp_timer_get_time();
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
          Log.printf("camera %s %s\n", c.name, c.alive ? "connected" : "lost");
        // bytes or pulses with no good BLOB point at the TX wire, not the XIAO (12-02)
        if (c.crcErrors || c.seqJumps || (!c.alive && (c.rxBytes || pulses)))
          Log.printf("camera %s: %u bytes, %u BLOBs, %u pulses, %u CRC errors, %u frame jumps, "
                        "cam %u fps\n", c.name, c.rxBytes, c.blobs, pulses, c.crcErrors, c.seqJumps,
                        c.camFps);
        c.blobs = c.crcErrors = c.seqJumps = c.rxBytes = 0;
      }
    }
    vTaskDelay(1);
  }
}

// The 'L' check (12-02): hold the ball still where both cameras see it and compare the printed
// point with a tape measure. Car frame as in the fit: x toward the thrower from the rim center,
// y to the car's left, z up from the rim. Tells a wrong tilt, height, left/right swap or flipped
// image apart before any throw: a swap or flip puts the point behind the car or below the floor.
// The XIAOs drop what stays still (a held ball) and start only from fast motion, so the check
// first turns both off on the XIAOs (SET_DETECT, not saved there) for LOOK_MS. Starting to catch,
// the time running out or the main board restarting turns them back on (12-03).
static uint32_t lookUntil = 0;  // millis; 0: detection as for catching

static void sendDetect(bool forCatching) {
  static uint8_t seq = 0;
  uint8_t pkt[8] = {0xA5, 0x5A, 1, T_SET_DETECT, seq++, (uint8_t)(forCatching ? 3 : 0)};
  uint16_t crc = crc16(pkt + 2, 4);
  pkt[6] = crc & 0xFF;
  pkt[7] = crc >> 8;
  for (Cam &c : cams) c.uart.write(pkt, sizeof pkt);
}

static void lookOff() {
  sendDetect(true);
  lookUntil = 0;
}

// From loop(): back to catching detection once LOOK_MS has passed.
static void lookTimeout() {
  if (lookUntil && (int32_t)(millis() - lookUntil) >= 0) {
    lookOff();
    Log.println("L check over: cameras back to moving objects only");
  }
}

static String lookCheck() {
  bool first = !lookUntil;
  sendDetect(false);  // again each time, in case a XIAO restarted
  lookUntil = millis() + LOOK_MS;
  if (!lookUntil) lookUntil = 1;
  if (first) return "兩台改成靜止的罐子也回報（60 秒），罐子拿著不動，1 秒後再按一次";
  int64_t now = esp_timer_get_time();
  String r;
  for (Cam &c : cams) {
    bool fresh = c.lastSeenUs && now - c.lastSeenUs < 300000;
    r += String(c.name) + (fresh ? " u " + String(c.lastU, 0) + " v " + String(c.lastV, 0) : " 沒看到") + "  ";
  }
  if (!(cams[0].lastSeenUs && cams[1].lastSeenUs && now - cams[0].lastSeenUs < 300000 &&
        now - cams[1].lastSeenUs < 300000))
    return r + "（兩台都要看到罐子）";
  fit::Vec3 c1 = cams[0].model.c, d1 = fit::ray(cams[0].model, cams[0].lastU, cams[0].lastV);
  fit::Vec3 c2 = cams[1].model.c, d2 = fit::ray(cams[1].model, cams[1].lastU, cams[1].lastV);
  // closest points of the two rays
  fit::Vec3 w = c1 - c2;
  float a = fit::dot(d1, d1), b = fit::dot(d1, d2), cc = fit::dot(d2, d2);
  float d = fit::dot(d1, w), e = fit::dot(d2, w), den = a * cc - b * b;
  if (fabsf(den) < 1e-6f) return r + "（兩條射線平行）";
  float s = (b * e - cc * d) / den, t = (a * e - b * d) / den;
  fit::Vec3 p1 = c1 + d1 * s, p2 = c2 + d2 * t, m = (p1 + p2) * 0.5f, g = p1 - p2;
  return r + "→ 罐子在 x " + String(m.x * 100, 0) + " y " + String(m.y * 100, 0) + " z " +
         String(m.z * 100, 0) + " cm（兩條射線差 " + String(sqrtf(fit::dot(g, g)) * 100, 0) +
         " cm" + (s < 0 || t < 0 ? "，在鏡頭後面" : "") + "）";
}

static void visionSetup() {
  cams[0].camAe = cams[1].camAe = 255;  // shown as - until a 12-09 XIAO reports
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
  sendDetect(true);  // a XIAO may still be in the 'L' check's mode from before a restart
  attachInterrupt(PIN_PULSE_A, pulseA, RISING);
  attachInterrupt(PIN_PULSE_B, pulseB, RISING);
  xTaskCreatePinnedToCore(visionTask, "vision", 8192, nullptr, 5, nullptr, 0);
}
