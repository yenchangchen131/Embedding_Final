// XIAO ESP32S3 Sense: find the thrown object and send its centroid to the main board.
// Two detectors ('M' switches): by color (default; tuned for a red 330 ml Coke can, also finds
// the orange ball) or by motion (three-frame difference, any object; see "motion mode").
// Board: XIAO_ESP32S3, PSRAM: OPI PSRAM. USB serial monitor 115200 for tuning and stats.
// Design doc 5.1 and 5.4: 240x176 YUV422, XCLK 24 MHz, frame pulse on D0, BLOB packets on
// UART (D3 TX, D7 RX; D6 until 12-02; XIAO A uses D2 since 12-03; TX on both D2 and D3 since
// 12-09) at 921600 bps.
// Since 12-08 loop() runs Grafcet1 (g1.h; IDEF0 A1, design doc 6.2), synthesized as in chapter 4:
// grab a frame (A11), frame pulse (A12), find the can (A13), send the BLOB (A14). The datapath it
// calls is just before setup().
//
// WIFI_VIEW 1 (testing only; the design has no Wi-Fi on the XIAO): Wi-Fi is off at boot unless
// turned on with 'W' (saved to NVS; off by default since 12-02: the car does not use it, and it
// draws current from the main board's 5 V). When on, it joins the network saved with
// 'w', or else WIFI_SSID, retrying every 10 s until it gets in, and prints the address to open.
// Detected pixels are tinted (see drawOverlay), the white box is where 'p' reads, the white
// cross is the reported centroid. The stream is JPEG-encoded on core 0, but at home on 11-10 it
// still cost 2-8 fps; 'i' stops it, and WIFI_VIEW 0 removes Wi-Fi for timing tests.
// http://<address>/snap returns one raw grayscale frame for calibration (tools/calib_capture.py).
//
// USB serial commands (end with Enter):
//   p              print Y, U, V inside the white box at the frame center (to tune the color)
//   m              print a 60x44 mask of the detected pixels ('#' hit, '.' none); in color
//                  mode also the Y, U, V range of the hits
//   c a b c d      set U min, U max, V min, V max, saved to NVS (same as SET_COLOR)
//   h k            hue rule: keep pixels with (V-128)*10 >= k*(128-U); 0 = off; saved to NVS
//   S n            camera saturation -4..4 (OV3660), saved to NVS
//   y n            set the minimum Y (drops dark pixels), saved to NVS
//   n k            smallest blob that can start a track (default 6 px), saved to NVS
//   x k            largest blob that can be the object (default 150 px), saved to NVS
//   e x g          fixed exposure x (aec_value) and gain g, saved to NVS; default 150 12
//   a              back to the sensor's auto exposure and gain, saved to NVS
//   E [0|1|n]      our auto exposure (12-09): keeps the frame's mean Y near a target by
//                  changing the fixed exposure and gain while nothing is tracked; no number
//                  switches, 1 on, 0 off (keeps the values it reached), n >= 40 sets the target
//                  and turns it on (default 120); saved to NVS. 'e' turns it off.
//   q              print the current settings
//   s              stats every second on/off
//   b              ignore areas that stay detected (faces, shirts, a held can) on/off; turn off
//                  to tune with 'p'
//   v              start tracks only from moving blobs on/off; turn off to tune with 'p'
//   t              per-frame trace of the blobs on/off (for throws)
//   M [0|1]        detect by color / by motion (no number: switch), saved to NVS
//   d n            motion mode: smallest brightness change that counts (default 25), saved to NVS
//   i              Wi-Fi view stream on/off (off keeps the full frame rate)
//   o              Wi-Fi view overlay on/off
//   w ssid pass    save the Wi-Fi network and restart; 'w' alone clears it (back to WIFI_SSID)
//   W              Wi-Fi on/off at boot, saved to NVS, and restart (default off)
//
// Over-the-air update (12-07): with Wi-Fi on, the board accepts a new build on port 3232 (host
// xiao-a / xiao-b, password OTA_PASS). On the car: 'A W' from the phone, tools/ota.sh, 'A W' again.
//
// From the main board over UART: SET_COLOR (U/V range), SET_CAMERA (exposure, gain) and
// SET_DETECT ('b' and 'v' from the main board, for its 'L' check; not saved, on again at boot).
// CMD (12-07): any of the commands above as text, typed on the phone ('A <command>' on the main
// board); the reply is sent back as TEXT (see OutTee).

#define WIFI_VIEW 1
// Network for the Wi-Fi view; one saved with 'w' takes precedence.
// WIFI_SSID / WIFI_PASS live in secrets.h (not in Git); copy secrets.example.h to start.
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef WIFI_SSID
#define WIFI_SSID ""
#define WIFI_PASS ""
#endif

#include "esp_camera.h"
#include <Preferences.h>
#include <esp_mac.h>
#include <esp_rom_gpio.h>
#include <soc/gpio_sig_map.h>
#if WIFI_VIEW
#include <WiFi.h>
#include "esp_http_server.h"
#include <ArduinoOTA.h>
#include "img_converters.h"
#endif

#define PIN_PULSE 1        // D0
#define PIN_UART_TX 4      // D3 (was D6 = GPIO 43 until 12-02: nothing came out of XIAO B's D6)
#define PIN_UART_TX_A 3    // D2 on XIAO A only (12-03: A's D3 sent nothing on the main board's
                           // 5 V); chosen by MAC in setup(), B stays on D3. Since 12-09 TX goes
                           // out on both D2 and D3 on both boards, so B's wire can move to D2
                           // (its D3 kept coming loose) without another build.
#define PIN_UART_RX 44     // D7
#define UART_BAUD 921600

#define W 240
#define H 176
#define EXPOSURE_AEC 150  // until 'e' or 'a' saves another setting (12-07)
#define EXPOSURE_GAIN 12

enum : uint8_t { T_BLOB = 0x31, T_CAM_STATUS = 0x32, T_SET_COLOR = 0x40, T_SET_CAMERA = 0x41,
                 T_SET_DETECT = 0x42, T_TEXT = 0x33, T_CMD = 0x43 };
#define TEXT_MAX 64  // longest T_CMD / T_TEXT payload
enum : uint8_t { ERR_NONE = 0, ERR_GRAB = 1 };

struct Color {
  uint8_t uMin, uMax, vMin, vMax, yMin;
  uint16_t minPixels;
  uint8_t hueK;  // tenths; see 'h'
};
// Coke red: V above 128 with U near 128. Backlit against the ceiling on 11-10 the can measured
// U 119-122, V 146-155, so the box is wide and the hue rule does the work: red has U close to
// 128, while skin and orange have U well below it (V-128 smaller than 1.5x(128-U)). Starting
// guess only; tune with 'p' and the green overlay. The silver ends and white text are not
// matched; only the red body is.
static Color color = {80, 135, 140, 255, 30, 6, 15};
static int8_t saturation = 2;

// Defined before the first function: Arduino puts its generated prototypes there.
struct Blob {
  int16_t u16, v16;  // centroid in 1/16 pixel
  uint16_t pixels;
  bool seen;
};

static Preferences prefs;
static uint16_t frameSeq = 0;
static uint8_t pktSeq = 0;
static uint16_t exposure = 0;  // 0 = auto
static uint8_t gain = 0;
static uint8_t errCode = ERR_NONE;
static bool printStats = true;

// Everything printed goes to the USB serial as before. For ECHO_MS after a command from the main
// board (T_CMD, 12-07), what loop() prints is also sent back in T_TEXT packets, so the reply of
// a command typed on the phone shows up on the main board's /l. Only loop()'s task sends, so the
// packets never interleave with the BLOB packets.
#define ECHO_MS 1500
static void sendPacket(uint8_t type, const uint8_t *payload, uint8_t len);
class OutTee : public Print {
 public:
  uint32_t echoUntil = 0;
  TaskHandle_t owner = nullptr;
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *p, size_t len) override {
    Serial.write(p, len);
    if (echoUntil && (int32_t)(millis() - echoUntil) < 0 && xTaskGetCurrentTaskHandle() == owner)
      for (size_t k = 0; k < len; k++) {
        buf[n++] = p[k];
        if (p[k] == '\n' || n == TEXT_MAX) { sendPacket(T_TEXT, buf, n); n = 0; }
      }
    return len;
  }

 private:
  uint8_t buf[TEXT_MAX];
  uint8_t n = 0;
};
static OutTee Out;

// The camera driver logs bad frames from cam_task, whose stack is too small for printf: on
// 11-10 the first such log crashed the board ("Stack canary watchpoint triggered (cam_task)",
// backtrace cam_hal.c:195 -> esp_log_write -> vprintf). Count the logs instead of printing them;
// loop() reports them with the stats.
static volatile uint32_t sysLogs = 0;
static const char *volatile sysLogFmt = nullptr;
static int countLog(const char *fmt, va_list) {
  sysLogs++;
  sysLogFmt = fmt;
  return 0;
}

#if WIFI_VIEW
static uint8_t *viewBuf, *viewWork;  // latest frame copied by loop(); the stream's own copy
static Blob viewBlob;
static uint8_t viewCells[W / 8 * (H / 8)], workCells[W / 8 * (H / 8)];  // cellState, CELL 8
static uint8_t *viewHits, *workHits;  // hitPair copies
static bool viewOn = true;
static volatile uint32_t viewSeq = 0, viewSent = 0;
static volatile int viewClients = 0;
static SemaphoreHandle_t viewLock;
static bool overlay = true;
// /snap (calibration): the handler asks, loop() copies the Y plane of the next frame.
static uint8_t *snapBuf;
static volatile bool snapWant = false, snapReady = false;
static volatile uint16_t snapSeq = 0;
#endif

// ---- camera ----

static bool initCamera() {
  camera_config_t c = {};
  c.pin_pwdn = -1;
  c.pin_reset = -1;
  c.pin_xclk = 10;
  c.pin_sccb_sda = 40;
  c.pin_sccb_scl = 39;
  c.pin_d7 = 48;
  c.pin_d6 = 11;
  c.pin_d5 = 12;
  c.pin_d4 = 14;
  c.pin_d3 = 16;
  c.pin_d2 = 18;
  c.pin_d1 = 17;
  c.pin_d0 = 15;
  c.pin_vsync = 38;
  c.pin_href = 47;
  c.pin_pclk = 13;
  c.xclk_freq_hz = 24000000;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_YUV422;
  c.frame_size = FRAMESIZE_HQVGA;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Out.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  // 11-11: tells the two XIAOs apart at boot (OV3660 0x3660, OV2640 0x26).
  Out.printf("camera sensor PID 0x%x\n", esp_camera_sensor_get()->id.PID);
  setSaturation(saturation);
  // Fixed short exposure (11-10 at home): auto exposure blurred the falling ball away and in a
  // dark room lowered the frame rate; 150 8 was too dark for the color to register.
  setExposure(prefs.getUShort("aec", EXPOSURE_AEC), prefs.getUChar("agc", EXPOSURE_GAIN));
  return true;
}

static void setSaturation(int level) {
  sensor_t *s = esp_camera_sensor_get();
  if (s->set_saturation(s, level) == 0) saturation = level;
  else Out.printf("saturation %d rejected\n", level);
}

// Our auto exposure ('E', 12-09). The sensor's own auto exposure blurred the falling ball and
// lowered the frame rate in a dark room (11-10), so the exposure stays fixed while a throw can
// happen and only moves in quiet spells: every AE_STEP_MS, if nothing was seen for AE_QUIET_MS,
// the frame's mean Y is compared with the target. Too dark: longer exposure up to AE_AEC_MAX
// (the 11-10 value; longer blurs), then more gain. Too bright: less gain down to AE_GAIN_FLOOR,
// then shorter exposure. A bright frame washes the red out; a dark one fails yMin.
#define AE_AEC_MIN 20
#define AE_AEC_MAX 150
#define AE_GAIN_FLOOR 4
#define AE_GAIN_MAX 30
#define AE_BAND 12       // no change within target +- AE_BAND
#define AE_STEP_MS 500
#define AE_QUIET_MS 1000
static bool autoExp = false;
static uint8_t aeTarget = 120;
static uint8_t meanY = 0;              // last frame's mean Y, every 16th pixel
static uint32_t aeLastStep = 0, aeLastSeen = 0;

static uint8_t frameMeanY(const uint8_t *img) {
  uint32_t sum = 0;
  for (int i = 0; i < W * H * 2; i += 32) sum += img[i];  // even bytes are Y
  return sum / (W * H * 2 / 32);
}

static void autoExposureStep(uint32_t now) {
  if (!autoExp || now - aeLastSeen < AE_QUIET_MS || now - aeLastStep < AE_STEP_MS) return;
  aeLastStep = now;
  int err = (int)aeTarget - meanY;
  if (abs(err) <= AE_BAND) return;
  uint16_t aec = exposure ? exposure : AE_AEC_MAX;
  int agc = exposure ? gain : 12;
  float f = meanY ? (float)aeTarget / meanY : 1.25f;
  f = f < 0.8f ? 0.8f : f > 1.25f ? 1.25f : f;
  if (err > 0) {
    if (aec < AE_AEC_MAX) aec = min(AE_AEC_MAX, (int)(aec * f) + 1);
    else if (agc < AE_GAIN_MAX) agc += err > 40 ? 2 : 1;
  } else {
    if (agc > AE_GAIN_FLOOR) agc -= err < -40 ? 2 : 1;
    else if (aec > AE_AEC_MIN) aec = max(AE_AEC_MIN, (int)(aec * f));
  }
  agc = constrain(agc, 0, AE_GAIN_MAX);
  if (aec != exposure || agc != gain) setExposure(aec, agc);
}

static void setAutoExposure(bool on) {
  autoExp = on;
  if (on && exposure == 0) setExposure(AE_AEC_MAX, 12);  // from the sensor's auto: start here
  prefs.putBool("autoexp", autoExp);
  prefs.putUChar("aetarget", aeTarget);
  if (!on) saveExposure();
  Out.printf("auto exposure %s, target Y %u, now exposure %u gain %u, mean Y %u (saved)\n",
             on ? "on" : "off", aeTarget, exposure, gain, meanY);
}

static void setExposure(uint16_t aec, uint8_t agc) {
  sensor_t *s = esp_camera_sensor_get();
  if (aec == 0) {
    s->set_exposure_ctrl(s, 1);
    s->set_gain_ctrl(s, 1);
  } else {
    s->set_exposure_ctrl(s, 0);
    s->set_aec_value(s, aec);
    s->set_gain_ctrl(s, 0);
    s->set_agc_gain(s, agc);
  }
  exposure = aec;
  gain = aec ? agc : 0;
}

// ---- detection ----

// Bytes come as Y0 U Y1 V: two pixels share one U and one V. Check the order with 'p'
// on a white sheet: U and V should be near 128.
static inline bool colorOk(uint8_t u, uint8_t v) {
  if (u < color.uMin || u > color.uMax || v < color.vMin || v > color.vMax) return false;
  return (v - 128) * 10 >= color.hueK * (128 - u);
}

static inline bool match(uint8_t y, uint8_t u, uint8_t v) {
  return y >= color.yMin && colorOk(u, v);
}

// Matching pixels are summed per 8x8 cell. A cell that matched in at least STATIC_HITS of the
// last 32 frames is static (a face, a red shirt, the can still in the hand) and is ignored with
// its 8 neighbours; a thrown can crosses a cell in 1-2 frames. The other cells are grouped into
// 8-connected blobs. A track starts only from a moving blob of minPixels or more (see "Motion"
// below; 'v' turns this off) and then follows the object (see "The reported blob").
#define CELL 8
#define GW (W / CELL)
#define GH (H / CELL)
#define NCELL (GW * GH)
#define STATIC_HITS 8
#define TRACK_FRAMES 5   // frames a reported track may go without a blob
#define TRACK_PX 40      // pairing radius around the predicted position (blob to blob)
#define FOLLOW_PX 20     // radius around the predicted position for a reported track
#define FOLLOW_MIN_PX 2  // smallest blob a reported track may continue with
#define STILL_FRAMES 8   // apex of a straight-up throw: about 3-5 frames under 2 px
#define MAX_BLOBS 64
#define MIN_STEP 6    // px per frame to start a track; lifting the ball by hand moved 2-6 (11-10)
#define JUMP_PX 100   // first step of a blob that was not moving yet
#define MOVE_STEPS 2  // reported from the third frame of a smooth, fast path
#define ACC_PX 6      // largest change of the step from one frame to the next
enum : uint8_t { CELL_NONE = 0, CELL_STATIC, CELL_OTHER, CELL_CHOSEN };

static uint32_t cellSx[NCELL], cellSy[NCELL], cellHist[NCELL];
static uint16_t cellN[NCELL];
static uint8_t cellState[NCELL];
static bool ignoreStatic = true, needMotion = true, trace = false;
static uint16_t candidates = 0;  // moving blobs this frame
static uint16_t blobCount = 0, staticCells = 0;

// Motion mode ('M'): a pixel is a hit when its Y differs from both of the last two frames by
// more than diffMin, after taking out the change of the frame's mean Y (fluorescent lamps
// flicker at 120 Hz). Comparing with one frame only would also mark where the object was a
// frame ago. Finds any object brighter or darker than what is behind it, whatever its color, but
// the camera must not move: the bin driving off is not handled yet.
static bool motionMode = false;
static uint8_t diffMin = 25;
// Largest blob that can be the object. In motion mode on 11-10 a moving arm or body made blobs of
// 150-2600 px and was reported; the ball was 3-70 px (blur included) at about 1 m.
static uint16_t maxPixels = 150;
static uint8_t prevY[2][W * H];
static int prevMean[2];
static uint8_t newest = 0, prevCount = 0;  // prevY[newest] is the last frame

static uint8_t hitPair[W / 2 * H];  // 1 where either pixel of the pair is a hit (overlay, 'm')

static Blob findBall(const uint8_t *img) {
  memset(cellSx, 0, sizeof cellSx);
  memset(cellSy, 0, sizeof cellSy);
  memset(cellN, 0, sizeof cellN);
  int mean = 0;
  if (motionMode) {
    uint32_t sum = 0;
    for (int i = 0; i < W * H * 2; i += 32) sum += img[i];
    mean = sum / (W * H * 2 / 32);
  }
  bool diff = motionMode && prevCount >= 2;
  const uint8_t *y1 = prevY[newest], *y2 = prevY[newest ^ 1];
  int off1 = mean - prevMean[newest], off2 = mean - prevMean[newest ^ 1];
  for (int y = 0; y < H; y++) {
    const uint8_t *row = img + y * W * 2;
    uint8_t *hits = hitPair + y * (W / 2);
    int rowCell = y / CELL * GW;
    for (int x = 0; x < W; x += 2) {
      const uint8_t *p = row + x * 2;
      int k = 0, sx = 0;
      if (diff) {
        for (int j = 0; j < 2; j++) {
          int i = y * W + x + j, v = p[2 * j];
          if (abs(v - y1[i] - off1) > diffMin && abs(v - y2[i] - off2) > diffMin) { k++; sx += x + j; }
        }
      } else if (!motionMode && colorOk(p[1], p[3])) {
        if (p[0] >= color.yMin) { k++; sx += x; }
        if (p[2] >= color.yMin) { k++; sx += x + 1; }
      }
      hits[x / 2] = k > 0;
      if (!k) continue;
      int c = rowCell + x / CELL;
      cellSx[c] += sx; cellSy[c] += k * y; cellN[c] += k;
    }
  }
  if (motionMode) {
    // this frame's Y replaces the older of the two
    newest ^= 1;
    uint8_t *dst = prevY[newest];
    for (int i = 0; i < W * H; i++) dst[i] = img[2 * i];
    prevMean[newest] = mean;
    if (prevCount < 2) prevCount++;
  } else {
    prevCount = 0;
  }

  static bool isStatic[NCELL];
  staticCells = 0;
  for (int c = 0; c < NCELL; c++) {
    cellHist[c] = cellHist[c] << 1 | (cellN[c] >= 2);
    isStatic[c] = __builtin_popcount(cellHist[c]) >= STATIC_HITS;
    staticCells += isStatic[c];
  }
  for (int c = 0; c < NCELL; c++) {
    cellState[c] = CELL_NONE;
    if (!cellN[c]) continue;
    bool nearStatic = false;
    int gx = c % GW, gy = c / GW;
    for (int dy = -1; dy <= 1 && ignoreStatic && !nearStatic; dy++)
      for (int dx = -1; dx <= 1; dx++) {
        int x = gx + dx, y = gy + dy;
        if (x >= 0 && x < GW && y >= 0 && y < GH && isStatic[y * GW + x]) { nearStatic = true; break; }
      }
    cellState[c] = nearStatic ? CELL_STATIC : CELL_OTHER;
  }

  // 8-connected blobs over the CELL_OTHER cells
  static int16_t label[NCELL];
  static uint16_t stack[NCELL];
  static uint32_t bx[MAX_BLOBS], by[MAX_BLOBS], bn[MAX_BLOBS];
  static Blob last = {};
  static uint16_t lastSeq = 0;
  memset(label, -1, sizeof label);
  int nb = 0;
  for (int c0 = 0; c0 < NCELL && nb < MAX_BLOBS; c0++) {
    if (cellState[c0] != CELL_OTHER || label[c0] >= 0) continue;
    bx[nb] = by[nb] = bn[nb] = 0;
    int top = 0;
    stack[top++] = c0;
    label[c0] = nb;
    while (top) {
      int c = stack[--top];
      bx[nb] += cellSx[c]; by[nb] += cellSy[c]; bn[nb] += cellN[c];
      int gx = c % GW, gy = c / GW;
      for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++) {
          int x = gx + dx, y = gy + dy, d = y * GW + x;
          if (x < 0 || x >= GW || y < 0 || y >= GH) continue;
          if (cellState[d] != CELL_OTHER || label[d] >= 0) continue;
          label[d] = nb;
          stack[top++] = d;
        }
    }
    nb++;
  }
  blobCount = nb;

  // Motion: each blob is paired with the previous frame's blob nearest to where that one was
  // heading (its position plus its last step, within TRACK_PX), or for a blob that was not
  // moving yet, nearest to its position within JUMP_PX: thrown close to the camera, the ball
  // moved more than 40 px a frame on 11-10. run counts consecutive steps that differ from the
  // previous step by at most ACC_PX or a quarter of that step, whichever is more (a thrown
  // object's step changes smoothly; gravity adds ~1-3 px per frame at 0.5-1 m). While run < MOVE_STEPS each step must also be at least MIN_STEP px; after
  // that slow steps count too, so the apex of a straight-up throw, where the step shrinks to zero
  // and turns around, keeps the track. A face that flickers in and out jumps around.
  static int32_t pu[MAX_BLOBS], pv[MAX_BLOBS], psu[MAX_BLOBS], psv[MAX_BLOBS];
  static uint8_t prun[MAX_BLOBS];
  static int pnb = 0;
  int32_t cu[MAX_BLOBS], cv[MAX_BLOBS], csu[MAX_BLOBS], csv[MAX_BLOBS];
  uint8_t crun[MAX_BLOBS];
  for (int i = 0; i < nb; i++) {
    // centroid in 1/16 px, pixel centres at x + 0.5
    cu[i] = (bx[i] * 16 + bn[i] / 2) / bn[i] + 8;
    cv[i] = (by[i] * 16 + bn[i] / 2) / bn[i] + 8;
    csu[i] = csv[i] = 0;
    crun[i] = 0;
    int j0 = -1;
    int32_t best = INT32_MAX;
    for (int j = 0; j < pnb; j++) {
      int32_t r = (prun[j] ? TRACK_PX : JUMP_PX) * 16;
      int32_t du = cu[i] - pu[j] - (prun[j] ? psu[j] : 0), dv = cv[i] - pv[j] - (prun[j] ? psv[j] : 0);
      int32_t d = du * du + dv * dv;
      if (d < r * r && d < best) { best = d; j0 = j; }
    }
    if (j0 < 0) continue;
    csu[i] = cu[i] - pu[j0];
    csv[i] = cv[i] - pv[j0];
    bool far = csu[i] * csu[i] + csv[i] * csv[i] >= MIN_STEP * 16 * MIN_STEP * 16;
    int32_t au = csu[i] - psu[j0], av = csv[i] - psv[j0];
    int32_t lim = max<int32_t>(ACC_PX * 16 * ACC_PX * 16, (psu[j0] * psu[j0] + psv[j0] * psv[j0]) / 16);
    bool smooth = prun[j0] == 0 || au * au + av * av <= lim;
    if (smooth && (far || prun[j0] >= MOVE_STEPS)) crun[i] = min(prun[j0] + 1, 255);
  }
  pnb = nb;
  memcpy(pu, cu, nb * sizeof cu[0]); memcpy(pv, cv, nb * sizeof cv[0]);
  memcpy(psu, csu, nb * sizeof csu[0]); memcpy(psv, csv, nb * sizeof csv[0]);
  memcpy(prun, crun, nb);

  // The reported blob. A track already being reported follows the blob nearest to where it was
  // heading (within FOLLOW_PX, FOLLOW_MIN_PX pixels or more), so it survives a few frames with
  // nothing found (up to TRACK_FRAMES), a jittery centroid or a 2-px blob near the apex (11-10
  // traces). It ends after STILL_FRAMES frames that moved less than 2 px (caught or held).
  // Otherwise a new track starts from the biggest blob that moved smoothly for MOVE_STEPS steps.
  static int32_t lastSu = 0, lastSv = 0;
  static bool following = false;
  static uint8_t still = 0;
  uint16_t gap = frameSeq - lastSeq;
  if (gap > TRACK_FRAMES || still >= STILL_FRAMES) following = false;
  int32_t eu = last.u16 + gap * lastSu, ev = last.v16 + gap * lastSv;
  int pick = -1;
  bool followed = false;
  if (following) {
    float bestD = FOLLOW_PX * 16.0f;
    for (int i = 0; i < nb; i++) {
      if (bn[i] < FOLLOW_MIN_PX || bn[i] > maxPixels) continue;
      float d = hypotf(cu[i] - eu, cv[i] - ev);
      if (d < bestD) { bestD = d; pick = i; }
    }
    followed = pick >= 0;
  }
  if (pick < 0) {
    candidates = 0;
    for (int i = 0; i < nb; i++) {
      if (bn[i] < color.minPixels || bn[i] > maxPixels) continue;
      if (needMotion && crun[i] < MOVE_STEPS) continue;
      candidates++;
      if (pick < 0 || bn[i] > bn[pick]) pick = i;
    }
  }

  if (trace && nb > 0) {
    // one line per frame with blobs: seq, then u,v px run per blob ('*' = reported)
    Out.printf("T %u", frameSeq);
    for (int i = 0; i < nb && i < 4; i++)
      Out.printf(" | %s%.0f,%.0f %u r%u", i == pick ? "*" : "", cu[i] / 16.0f, cv[i] / 16.0f, bn[i], crun[i]);
    Out.println();
  }

  Blob b = {0, 0, 0, false};
  if (pick >= 0) {
    b = {(int16_t)cu[pick], (int16_t)cv[pick], (uint16_t)min<uint32_t>(bn[pick], 65535), true};
    for (int c = 0; c < NCELL; c++)
      if (label[c] == pick) cellState[c] = CELL_CHOSEN;
    if (followed) {
      lastSu = (cu[pick] - last.u16) / gap;
      lastSv = (cv[pick] - last.v16) / gap;
    } else {
      lastSu = csu[pick];
      lastSv = csv[pick];
      still = 0;
    }
    bool slow = lastSu * lastSu + lastSv * lastSv < 2 * 16 * 2 * 16;
    still = slow ? min(still + 1, 255) : 0;
    following = true;
    last = b;
    lastSeq = frameSeq;
    // the tracked object does not count toward static cells: a straight-up throw passes the
    // same cells going up, at the apex and coming down
    for (int c = 0; c < NCELL; c++)
      if (label[c] == pick) cellHist[c] &= ~1u;
  }
  return b;
}

static void printCenter(const uint8_t *img) {
  int x = W / 2 & ~1, y = H / 2;
  const uint8_t *p = img + (y * W + x) * 2;
  // 5x5 pairs around the center, averaged
  uint32_t sy = 0, su = 0, sv = 0, k = 0;
  for (int dy = -2; dy <= 2; dy++)
    for (int dx = -4; dx <= 4; dx += 2) {
      const uint8_t *q = img + ((y + dy) * W + x + dx) * 2;
      sy += q[0] + q[2]; su += q[1]; sv += q[3]; k++;
    }
  Out.printf("center raw %u %u %u %u | Y %u U %u V %u (5x5 avg)\n", p[0], p[1], p[2], p[3],
                sy / (2 * k), su / k, sv / k);
}

static void printMask(const uint8_t *img) {
  for (int y = 0; y < H; y += 4) {
    char line[W / 4 + 1];
    for (int x = 0; x < W; x += 4) {
      line[x / 4] = hitPair[y * (W / 2) + x / 2] ? '#' : '.';
    }
    line[W / 4] = 0;
    Out.println(line);
  }
  if (motionMode) return;
  // what the matching pixels look like, over the full frame
  uint32_t n = 0, sy = 0, su = 0, sv = 0;
  uint8_t lo[3] = {255, 255, 255}, hi[3] = {0, 0, 0};
  for (int i = 0; i < W * H * 2; i += 4) {
    const uint8_t *p = img + i;
    for (int k = 0; k < 2; k++) {
      uint8_t yuv[3] = {p[2 * k], p[1], p[3]};
      if (!match(yuv[0], yuv[1], yuv[2])) continue;
      n++; sy += yuv[0]; su += yuv[1]; sv += yuv[2];
      for (int j = 0; j < 3; j++) { lo[j] = min(lo[j], yuv[j]); hi[j] = max(hi[j], yuv[j]); }
    }
  }
  if (n == 0) { Out.println("no matching pixels"); return; }
  Out.printf("%u matching px: Y %u (%u-%u) U %u (%u-%u) V %u (%u-%u)\n", n, sy / n, lo[0], hi[0],
                su / n, lo[1], hi[1], sv / n, lo[2], hi[2]);
}

// ---- Wi-Fi view ----

#if WIFI_VIEW
// One pixel set to brightness y; its pair's U and V become neutral (white or gray).
static void setPx(uint8_t *img, int x, int y, uint8_t lum) {
  if (x < 0 || x >= W || y < 0 || y >= H) return;
  uint8_t *p = img + (y * W + (x & ~1)) * 2;
  p[(x & 1) * 2] = lum;
  p[1] = 128;
  p[3] = 128;
}

static void drawOverlay(uint8_t *img, const Blob &b, const uint8_t *cells, const uint8_t *hits) {
  // detected pixels: green = reported blob, yellow = other blobs, blue = static (ignored).
  // Only U and V change, so the shape is still visible.
  static const uint8_t tint[4][2] = {{128, 128}, {255, 100}, {16, 146}, {0, 0}};
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x += 2) {
      uint8_t *p = img + (y * W + x) * 2;
      if (!hits[y * (W / 2) + x / 2]) continue;
      const uint8_t *t = tint[cells[y / CELL * GW + x / CELL]];
      p[1] = t[0];
      p[3] = t[1];
    }
  // the area printCenter() averages: x 116-125, y 86-90
  for (int x = 115; x <= 126; x++) { setPx(img, x, 85, 255); setPx(img, x, 91, 255); }
  for (int y = 85; y <= 91; y++) { setPx(img, 115, y, 255); setPx(img, 126, y, 255); }
  if (b.seen) {
    int cx = b.u16 / 16, cy = b.v16 / 16;
    for (int d = -6; d <= 6; d++) { setPx(img, cx + d, cy, 255); setPx(img, cx, cy + d, 255); }
  }
}

static esp_err_t indexHandler(httpd_req_t *req) {
  static const char html[] =
      "<!doctype html><meta name=viewport content='width=device-width'><title>BinCam</title>"
      "<body style='margin:0;background:#222'><img id=v style='width:100%;max-width:960px;"
      "image-rendering:pixelated'><script>v.src='http://'+location.hostname+':81/stream'</script>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, html, sizeof html - 1);
}

// /snap: the next frame's brightness (Y) as a PGM, 240x176, no overlay and no JPEG loss, for
// checkerboard calibration (tools/calib_capture.py). The comment line carries the frame number.
static esp_err_t snapHandler(httpd_req_t *req) {
  snapReady = false;
  snapWant = true;
  for (int i = 0; i < 100 && !snapReady; i++) vTaskDelay(pdMS_TO_TICKS(5));
  if (!snapReady) {
    snapWant = false;
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no frame");
    return ESP_FAIL;
  }
  char head[48];
  int n = snprintf(head, sizeof head, "P5\n# frame %u\n%d %d\n255\n", snapSeq, W, H);
  httpd_resp_set_type(req, "image/x-portable-graymap");
  httpd_resp_send_chunk(req, head, n);
  httpd_resp_send_chunk(req, (const char *)snapBuf, W * H);
  return httpd_resp_send_chunk(req, NULL, 0);
}

// MJPEG on its own server (port 81): a stream never returns, and each server runs one
// request at a time.
static esp_err_t streamHandler(httpd_req_t *req) {
  char part[96];
  uint32_t shown = viewSeq;
  esp_err_t res = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  viewClients++;
  while (res == ESP_OK) {
    if (viewSeq == shown) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
    xSemaphoreTake(viewLock, portMAX_DELAY);
    memcpy(viewWork, viewBuf, W * H * 2);
    Blob b = viewBlob;
    memcpy(workCells, viewCells, sizeof workCells);
    memcpy(workHits, viewHits, W / 2 * H);
    shown = viewSeq;
    xSemaphoreGive(viewLock);
    if (overlay) drawOverlay(viewWork, b, workCells, workHits);
    uint8_t *jpg;
    size_t len;
    if (!fmt2jpg(viewWork, W * H * 2, W, H, PIXFORMAT_YUV422, 80, &jpg, &len)) break;
    int n = snprintf(part, sizeof part,
                     "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", len);
    res = httpd_resp_send_chunk(req, part, n);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)jpg, len);
    free(jpg);
    viewSent++;
  }
  viewClients--;
  return res;
}

static void startServer(uint16_t port, const char *uri, esp_err_t (*handler)(httpd_req_t *),
                        const char *uri2 = nullptr, esp_err_t (*handler2)(httpd_req_t *) = nullptr) {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = port;
  cfg.ctrl_port = 32768 + port;
  cfg.core_id = 0;  // detection runs in loop() on core 1
  cfg.stack_size = 8192;
  httpd_handle_t h = NULL;
  httpd_uri_t u = {uri, HTTP_GET, handler, NULL};
  if (httpd_start(&h, &cfg) == ESP_OK) {
    httpd_register_uri_handler(h, &u);
    httpd_uri_t u2 = {uri2, HTTP_GET, handler2, NULL};
    if (uri2) httpd_register_uri_handler(h, &u2);
  } else {
    Out.printf("HTTP server on port %u failed\n", port);
  }
}

static String wifiSsid, wifiPass;

static void startView() {
  viewBuf = (uint8_t *)ps_malloc(W * H * 2);
  viewWork = (uint8_t *)ps_malloc(W * H * 2);
  viewHits = (uint8_t *)ps_malloc(W / 2 * H);
  workHits = (uint8_t *)ps_malloc(W / 2 * H);
  viewLock = xSemaphoreCreateMutex();
  snapBuf = (uint8_t *)ps_malloc(W * H);
  Preferences w;
  w.begin("wifi", true);
  wifiSsid = w.getString("ssid", "");
  wifiPass = w.getString("pass", "");
  w.end();
  if (!wifiSsid.length()) { wifiSsid = WIFI_SSID; wifiPass = WIFI_PASS; }
  if (!wifiSsid.length()) {
    Out.println("Wi-Fi view: no network set (WIFI_SSID or 'w')");
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // power save delays packets by up to ~100 ms
  // Fixed addresses, chosen by the board's MAC so the same build runs on both: A .55, B .56.
  //   TrashCatcher (the car's own access point, firmware/car): 192.168.4.x, so the phone on that
  //     network sees both views from the car's page. Save it with 'w TrashCatcher catch1234'.
  //   KsLab-2.4G (lab, 192.168.10.x): .55 and .56 are inside the router's DHCP range, so another
  //     device could get the same address.
  // On any other network the board falls back to DHCP.
  String mac = WiFi.macAddress();
  int last = mac == "E0:72:A1:FC:03:74" ? 55 : mac == "E0:72:A1:FC:01:EC" ? 56 : 0;
  int net = wifiSsid == "TrashCatcher" ? 4 : wifiSsid == "KsLab-2.4G" ? 10 : 0;
  if (last && net) {
    IPAddress gw(192, 168, net, 1);
    WiFi.config(IPAddress(192, 168, net, last), gw, IPAddress(255, 255, 255, 0), gw);
  }
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  Out.printf("Wi-Fi view: joining %s\n", wifiSsid.c_str());
  startServer(80, "/", indexHandler, "/snap", snapHandler);
  startServer(81, "/stream", streamHandler);
}

#define OTA_PASS "catch1234"

static void startOta() {
  String mac = WiFi.macAddress();
  ArduinoOTA.setHostname(mac == "E0:72:A1:FC:03:74" ? "xiao-a" : mac == "E0:72:A1:FC:01:EC" ? "xiao-b" : "xiao");
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([] { Out.println("OTA: receiving a new build"); });
  ArduinoOTA.onEnd([] { Out.println("OTA: done, restarting"); });
  ArduinoOTA.onError([](ota_error_t e) { Out.printf("OTA: error %u\n", e); });
  ArduinoOTA.begin();
}

// Called once a second from loop(): prints the address once joined, and starts over every 10 s
// while not joined (also after the network drops).
static void checkWifi() {
  static bool joined = false;
  static uint32_t since = millis();
  if (!wifiSsid.length()) return;
  if (WiFi.status() == WL_CONNECTED) {
    static bool otaStarted = false;
    if (!joined) Out.printf("Wi-Fi view: on %s, open http://%s/\n", wifiSsid.c_str(),
                               WiFi.localIP().toString().c_str());
    if (!otaStarted) { startOta(); otaStarted = true; }
    joined = true;
    since = millis();
    return;
  }
  if (joined) Out.printf("Wi-Fi view: lost %s\n", wifiSsid.c_str());
  joined = false;
  if (millis() - since < 10000) return;
  Out.printf("Wi-Fi view: could not join %s, retrying\n", wifiSsid.c_str());
  WiFi.disconnect();
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  since = millis();
}

static void toggleWifi() {
  Preferences w;
  w.begin("wifi");
  bool on = !w.getBool("on", false);
  w.putBool("on", on);
  w.end();
  Out.printf("Wi-Fi %s at boot, restarting\n", on ? "on" : "off");
  delay(100);
  ESP.restart();
}

static void saveWifi(const char *args) {
  char ssid[33] = "", pass[65] = "";
  sscanf(args, "%32s %64s", ssid, pass);
  Preferences w;
  w.begin("wifi");
  w.putString("ssid", ssid);
  w.putString("pass", pass);
  w.end();
  Out.printf(ssid[0] ? "Wi-Fi %s saved, restarting\n" : "Wi-Fi cleared, restarting\n", ssid);
  delay(100);
  ESP.restart();
}

// Called from loop() with every frame; copies at most 15 times a second while someone watches.
static void offerView(const uint8_t *img, const Blob &b) {
  static uint32_t lastCopy = 0;
  if (!viewOn || viewClients == 0 || millis() - lastCopy < 66) return;
  if (xSemaphoreTake(viewLock, 0) != pdTRUE) return;  // the stream is copying; skip this frame
  memcpy(viewBuf, img, W * H * 2);
  viewBlob = b;
  memcpy(viewCells, cellState, sizeof viewCells);
  memcpy(viewHits, hitPair, W / 2 * H);
  viewSeq++;
  xSemaphoreGive(viewLock);
  lastCopy = millis();
}
#endif

// ---- packets: A5 5A, length, type, seq, payload, CRC16-CCITT over length..payload ----

static uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)*d++ << 8;
    for (int i = 0; i < 8; i++) crc = crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

static void sendPacket(uint8_t type, const uint8_t *payload, uint8_t len) {
  uint8_t buf[TEXT_MAX + 7];
  buf[0] = 0xA5; buf[1] = 0x5A;
  buf[2] = len; buf[3] = type; buf[4] = pktSeq++;
  memcpy(buf + 5, payload, len);
  uint16_t crc = crc16(buf + 2, len + 3);
  buf[5 + len] = crc & 0xFF;
  buf[6 + len] = crc >> 8;
  Serial1.write(buf, len + 7);
}

static void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }

static void sendBlob(const Blob &b) {
  uint8_t p[9];
  put16(p, frameSeq);
  put16(p + 2, b.u16);
  put16(p + 4, b.v16);
  put16(p + 6, b.pixels);
  p[8] = b.seen;
  sendPacket(T_BLOB, p, sizeof p);
}

// Auto exposure state for the phone page (12-09): 0 off, 1 adjusting, 2 settled, 3 too dark
// at the longest exposure and highest gain, 4 too bright at the shortest exposure and lowest gain.
static uint8_t aeState() {
  if (!autoExp) return 0;
  int err = (int)aeTarget - meanY;
  if (abs(err) <= AE_BAND) return 2;
  if (err > 0 && exposure >= AE_AEC_MAX && gain >= AE_GAIN_MAX) return 3;
  if (err < 0 && exposure <= AE_AEC_MIN && gain <= AE_GAIN_FLOOR) return 4;
  return 1;
}

// fps, exposure, error code; since 12-09 also gain, mean Y and the auto exposure state.
static void sendStatus(uint8_t fps) {
  uint8_t p[7] = {fps, 0, 0, errCode, gain, meanY, aeState()};
  put16(p + 1, exposure);
  sendPacket(T_CAM_STATUS, p, sizeof p);
}

static void printColor(const char *note) {
  Out.printf("detect by %s, color U %u-%u V %u-%u hue %u Ymin %u, diff %u, pixels %u-%u, "
                "saturation %d, exposure %u gain %u%s%s\n", motionMode ? "motion" : "color",
                color.uMin, color.uMax, color.vMin, color.vMax, color.hueK, color.yMin, diffMin,
                color.minPixels, maxPixels, saturation, exposure, gain,
                autoExp ? " (auto exposure on)" : "", note);
}

static void saveColor() {
  prefs.putBytes("color", &color, sizeof color);
  prefs.putChar("sat", saturation);
  prefs.putBool("motion", motionMode);
  prefs.putUChar("diff", diffMin);
  prefs.putUShort("maxpx", maxPixels);
  printColor(" (saved)");
}

// Exposure is saved since 12-07, so a value set from the phone survives a restart.
static void saveExposure() {
  prefs.putUShort("aec", exposure);
  prefs.putUChar("agc", gain);
}

// Packets from the main board.
static void runCommand(char *line);

static void readUart() {
  static uint8_t buf[TEXT_MAX + 7];
  static size_t n = 0;
  while (Serial1.available()) {
    uint8_t c = Serial1.read();
    if ((n == 0 && c != 0xA5) || (n == 1 && c != 0x5A)) { n = 0; continue; }
    buf[n++] = c;
    if (n >= 3 && buf[2] > sizeof buf - 7) { n = 0; continue; }
    if (n < 3 || n < (size_t)buf[2] + 7) continue;
    uint8_t len = buf[2], type = buf[3];
    uint16_t crc = buf[5 + len] | buf[6 + len] << 8;
    n = 0;
    if (crc != crc16(buf + 2, len + 3)) continue;
    const uint8_t *p = buf + 5;
    if (type == T_SET_COLOR && len == 4) {
      color.uMin = p[0]; color.uMax = p[1]; color.vMin = p[2]; color.vMax = p[3];
      saveColor();
    } else if (type == T_SET_CAMERA && len == 3) {
      autoExp = false;   // not saved: the main board's setting holds until the next restart
      setExposure(p[0] | p[1] << 8, p[2]);
    } else if (type == T_SET_DETECT && len == 1) {
      ignoreStatic = p[0] & 1;
      needMotion = p[0] & 2;
      Out.printf("main board: ignore static %s, moving only %s\n", ignoreStatic ? "on" : "off",
                    needMotion ? "on" : "off");
    } else if (type == T_CMD && len > 0) {
      char line[TEXT_MAX + 1];
      memcpy(line, p, len);
      line[len] = 0;
      Out.echoUntil = (millis() + ECHO_MS) | 1;
      Out.printf("> %s\n", line);
      runCommand(line);
    }
  }
}

// ---- USB commands ----

static char pending = 0;  // 'p' or 'm', handled on the next frame

static void readUsb() {
  static char line[112];
  static size_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (n < sizeof line - 1) line[n++] = c;
      continue;
    }
    if (n == 0) continue;
    line[n] = 0;
    n = 0;
    runCommand(line);
  }
}

// One command line, from the USB serial or from the main board (T_CMD).
static void runCommand(char *line) {
  {
    int a, b, c2, d;
    switch (line[0]) {
      case 'p': case 'm': pending = line[0]; break;
      case 'c':
        if (sscanf(line + 1, "%d %d %d %d", &a, &b, &c2, &d) == 4) {
          color.uMin = a; color.uMax = b; color.vMin = c2; color.vMax = d;
          saveColor();
        }
        break;
      case 'y': if (sscanf(line + 1, "%d", &a) == 1) { color.yMin = a; saveColor(); } break;
      case 'n': if (sscanf(line + 1, "%d", &a) == 1) { color.minPixels = a; saveColor(); } break;
      case 'h': if (sscanf(line + 1, "%d", &a) == 1) { color.hueK = a; saveColor(); } break;
      case 'S': if (sscanf(line + 1, "%d", &a) == 1) { setSaturation(a); saveColor(); } break;
      case 'e':
        if (sscanf(line + 1, "%d %d", &a, &b) == 2) {
          if (autoExp) { autoExp = false; prefs.putBool("autoexp", false); }
          setExposure(a, b);
          saveExposure();
          Out.printf("exposure %d gain %d (saved)\n", a, b);
        }
        break;
      case 'E':
        if (sscanf(line + 1, "%d", &a) == 1) {
          if (a >= 40 && a <= 230) aeTarget = a;
          setAutoExposure(a != 0);
        } else {
          setAutoExposure(!autoExp);
        }
        break;
      case 'a': if (autoExp) { autoExp = false; prefs.putBool("autoexp", false); }
        setExposure(0, 0); saveExposure(); Out.println("auto exposure (saved)"); break;
      case 's': printStats = !printStats; break;
      case 't': trace = !trace; break;
      case 'M':  // 'M' toggles, 'M 0' color, 'M 1' motion (12-07: the phone sends both cameras)
        motionMode = sscanf(line + 1, "%d", &a) == 1 ? a != 0 : !motionMode;
        saveColor();
        break;
      case 'q': printColor(""); break;
      case 'x': if (sscanf(line + 1, "%d", &a) == 1) { maxPixels = a; saveColor(); } break;
      case 'd': if (sscanf(line + 1, "%d", &a) == 1) { diffMin = a; saveColor(); } break;
      case 'v':
        needMotion = !needMotion;
        Out.printf("moving only %s\n", needMotion ? "on" : "off");
        break;
      case 'b':
        ignoreStatic = !ignoreStatic;
        Out.printf("ignore static %s\n", ignoreStatic ? "on" : "off");
        break;
#if WIFI_VIEW
      case 'i': viewOn = !viewOn; Out.printf("view stream %s\n", viewOn ? "on" : "off"); break;
      case 'o': overlay = !overlay; Out.printf("overlay %s\n", overlay ? "on" : "off"); break;
      case 'w': saveWifi(line + 1); break;
      case 'W': toggleWifi(); break;
#endif
    }
  }
}

// ---- Grafcet1's datapath (the controller is g1.h) ----
static bool camReady = false;          // the camera started in setup()
static camera_fb_t *fb = nullptr;      // the frame of this pass
static Blob blob = {};                 // what A13 found in it
static uint32_t findUs = 0;            // time A13 took
// once-a-second stats
static uint32_t statStart = 0, frames = 0, seenFrames = 0, procUs = 0, procMaxUs = 0;
static uint32_t blobFrames = 0;
static Blob lastSeenBlob = {};

static bool frameReady() { return fb != nullptr; }

// Commands from the main board (UART), from the USB serial monitor, and OTA updates.
static void readCommands() {
  readUart();
  readUsb();
#if WIFI_VIEW
  if (WiFi.status() == WL_CONNECTED) ArduinoOTA.handle();
#endif
}

// A11: the next frame (waits until the camera has one).
static void a11Grab() { fb = esp_camera_fb_get(); }

// A12: frame pulse; the main board timestamps its rising edge.
static void a12Pulse() {
  digitalWrite(PIN_PULSE, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_PULSE, LOW);
  frameSeq++;
}

// A13: find the can in the frame.
static void a13FindCan() {
  uint32_t t0 = micros();
  blob = findBall(fb->buf);
  findUs = micros() - t0;
}

// Step 14 after a14Send() (IDEF0 A14 "送出觀測、調曝光", 12-09): one auto exposure step, only
// once nothing has been tracked for AE_QUIET_MS (autoExposureStep() above).
static void adjustExposure() {
  uint32_t now = millis();
  if (blob.seen) aeLastSeen = now;
  autoExposureStep(now);
}

// A14: send the BLOB, then the extras (tuning prints, Wi-Fi view, snapshot), give the frame back,
// and once a second the status packet and the stats.
static void a14Send() {
  sendBlob(blob);
  meanY = frameMeanY(fb->buf);

  if (pending == 'p') printCenter(fb->buf);
  if (pending == 'm') printMask(fb->buf);
  pending = 0;
#if WIFI_VIEW
  offerView(fb->buf, blob);
  if (snapWant) {
    for (int i = 0; i < W * H; i++) snapBuf[i] = fb->buf[i * 2];  // YUYV: Y at even bytes
    snapSeq = frameSeq;
    snapWant = false;
    snapReady = true;
  }
#endif
  esp_camera_fb_return(fb);
  fb = nullptr;

  frames++;
  seenFrames += blob.seen;
  blobFrames += blobCount > 0;
  procUs += findUs;
  if (findUs > procMaxUs) procMaxUs = findUs;
  if (blob.seen) lastSeenBlob = blob;

  uint32_t now = millis();
  if (now - statStart >= 1000) {
    float fps = frames * 1000.0f / (now - statStart);
    sendStatus((uint8_t)(fps + 0.5f));
    if (printStats) {
      Out.printf("%.1f fps, find %.2f ms (max %.2f), seen %u/%u, last u %.1f v %.1f px %u, "
                    "frames with blobs %u, static cells %u, Y %u, exp %u/%u%s", fps, procUs / 1000.0f / frames,
                    procMaxUs / 1000.0f, seenFrames, frames, lastSeenBlob.u16 / 16.0f,
                    lastSeenBlob.v16 / 16.0f, lastSeenBlob.pixels, blobFrames, staticCells, meanY,
                    exposure, gain, autoExp ? " auto" : "");
#if WIFI_VIEW
      Out.printf(", view %u fps", viewSent);
      viewSent = 0;
#endif
      if (sysLogs) {
        // fmt looks like "W (%u) %s: FB-OVF\n" with color codes; keep the message part
        const char *f = sysLogFmt, *m = f ? strstr(f, "%s: ") : nullptr;
        Out.printf(", %u driver logs, last \"", sysLogs);
        for (const char *c = m ? m + 4 : f; c && *c && *c != '\n' && *c != '\033'; c++) Out.write((uint8_t)*c);
        Out.print('"');
        sysLogs = 0;
      }
      Out.println();
    }
    statStart = now;
#if WIFI_VIEW
    checkWifi();
#endif
    frames = seenFrames = procUs = procMaxUs = blobFrames = 0;
    errCode = ERR_NONE;
  }
}

// X15: no frame came; reported in the next status packet.
static void noteGrabError() { errCode = ERR_GRAB; }

#include "g1.h"

void setup() {
  rst1();
  Serial.begin(115200);
  Out.owner = xTaskGetCurrentTaskHandle();
  esp_log_set_vprintf(countLog);
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  bool isA = mac[4] == 0x03 && mac[5] == 0x74;  // A e0:72:a1:fc:03:74, B e0:72:a1:fc:01:ec
  int txPin = isA ? PIN_UART_TX_A : PIN_UART_TX;
  Serial1.begin(UART_BAUD, SERIAL_8N1, PIN_UART_RX, txPin);
  // the same TX signal on the other pin as well (the GPIO matrix can drive several pins)
  int txOther = txPin == PIN_UART_TX_A ? PIN_UART_TX : PIN_UART_TX_A;
  pinMode(txOther, OUTPUT);
  esp_rom_gpio_connect_out_signal(txOther, U1TXD_OUT_IDX, false, false);
  pinMode(PIN_PULSE, OUTPUT);
  digitalWrite(PIN_PULSE, LOW);
  delay(2000);

  prefs.begin("can");  // the orange ball's range stays under "ball"
  if (prefs.getBytesLength("color") == sizeof color) prefs.getBytes("color", &color, sizeof color);
  saturation = prefs.getChar("sat", saturation);
  motionMode = prefs.getBool("motion", motionMode);
  diffMin = prefs.getUChar("diff", diffMin);
  maxPixels = prefs.getUShort("maxpx", maxPixels);
  autoExp = prefs.getBool("autoexp", false);
  aeTarget = prefs.getUChar("aetarget", aeTarget);
  if (!initCamera()) {
    errCode = ERR_GRAB;
    return;   // Grafcet1 stays in X10
  }
  camReady = true;
  statStart = millis();
  printColor("");
  Out.printf("XIAO %s, TX on D2 and D3\n", isA ? "A" : "B (or unknown)");
#if WIFI_VIEW
  Preferences w;
  w.begin("wifi", true);
  bool wifiOn = w.getBool("on", false);
  w.end();
  if (wifiOn) startView();
  else Out.println("Wi-Fi off ('W' turns it on and restarts)");
#endif
}

// Chapter 4: main() { while (1) grafcet(); } -- loop() is the while (1).
void loop() { grafcet1(); }
