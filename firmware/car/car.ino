// ESP32-S3-DevKitM-1: the whole car. Cameras -> landing point -> the base drives the bin there,
// then back home (design doc 2.3, 5.2-5.7). Status and control from a phone over the board's own
// Wi-Fi (design doc 5.3, the "optional" web page), from the BOOT key and LED, or from the serial
// monitor (115200).
// Board: ESP32S3 Dev Module.
//
// The controllers are synthesized from the GRAFCETs in design doc 6.2 as in chapter 4, and kept
// apart from the datapath they drive:
//   steps.h   the step flags of the three charts (X[k] is step k of the drawings)
//   g0.h      G0, the main controller (IDEF0 A0), and Grafcet3, driving to the landing point (A3)
//   g2.h      Grafcet2, the landing point (A2); runs in the vision task
// Datapath:
//   drive.h   1 kHz control loop, planner, odometry, pose history (from firmware/base_test): A3's
//             functions, and the stall and battery checks of A4
//   vision.h  both cameras, the rays and the fit (from firmware/catcher): A2's functions
//   web.h     Wi-Fi access point and the phone page; /l reads the serial output (log.h): A5
//   car.ino   G0's and Grafcet3's conditions and actions, commands, BOOT key, LED
// test/sim_charts.cpp runs g0.h and g2.h on a computer against a simple model of the car.
//
// G0 in short (the full list is in g0.h): X0 INIT (white) -> X1 IDLE (green) -> start -> X2 CATCH
// (blue; here is home; Grafcet2 and Grafcet3 run) -> X4 JUDGE (blue blinking, 1.5 s) -> X5 HOMING
// (cyan) -> X2 ... ; X6 HOMING from IDLE (cyan); X7 STOP (red) on 'S', a stalled wheel, low
// battery, a camera lost while catching or homing over 4 s.
// A start that cannot go ahead answers why (battery switch off, battery low, a camera missing).
// Battery under 10.5 V: the LED blinks yellow in X1 (design doc 5.2).
//
// Serial and phone commands (the phone sends the same text):
//   C start catching   I idle   H home   S stop   R reset after stop   Y / N caught / missed
//   X clear the throw count, last throw and catch count   z make here home   p settings   o odometry   q status line
//   in IDLE only: d <i> <duty> fixed duty until s (for measuring), c wheel check, w <i> <rpm>, x <i>, m <dx> <dy> (cm), v <vx> <vy> (m/s, until s),
//   j <vx> <vy> (m/s, stops 0.5 s after the last one: phone drive), s stop moving
//   a, u, g, f, i, b, k as in base_test
//   e <scale> <yaw>  strafe slip correction of the odometry (drive.h; 'e 1 0' off)
//   t <k>          heading hold gain kTheta (rad/s per rad of heading, default 8)
//   A <cmd>, B <cmd>, AB <cmd>  send a trash_detect command (M 0 / M 1, e x g, a, q, p, ...) to
//                  XIAO A, B or both; the reply is printed as "XIAO A: ..." (any step)

#include "log.h"
#include "steps.h"
#include "drive.h"
#include "vision.h"

#define PIN_LED 48
#define PIN_BOOT 0
#define JOY_TIMEOUT_MS 500
#define WARN_V 10.5f

// G0's inputs: requests from commands and the BOOT key, true for one tick
static bool reqCatch, reqIdle, reqHome, reqStop, reqReset;
static bool btnShort, btnLong;

#include "g0.h"

// phone drive
static bool joyActive = false;
static uint32_t lastJoyMs = 0;

// catch count, marked by hand from the phone or 'Y' / 'N'
static uint32_t caught = 0, missed = 0, markedThrow = 0;

// Name of the mode for the phone page and the status line.
static const char *stepName() {
  if (X[X0_INIT]) return "INIT";
  if (X[X1_IDLE]) return "IDLE";
  if (X[X4_JUDGE]) return "JUDGE";
  if (X[X5_HOMING] || X[X6_HOMING_IDLE]) return "HOMING";
  if (X[X7_STOP]) return "STOP";
  return "CATCHING";   // X2
}

static String stopReason() {
  switch (stopCause) {
    case STOP_PRESSED: return "stop pressed";
    case STOP_STALL: return "a wheel stalled";
    case STOP_BATTERY: return "battery under " + String(vCut, 1) + " V (clears at 11.0 V or with the switch off)";
    case STOP_CAMERA: return "a camera was lost";
    case STOP_HOME_TIME: return "homing timed out";
    default: return "";
  }
}

// Why catching cannot start now; empty if it can.
static String startBlock() {
  if (lowBat) return "電池電壓太低：關掉電池開關、充電後再打開";
  if (!batteryOn) return "電池開關沒開";
  if (!cams[0].alive && !cams[1].alive) return "鏡頭 A、B 都沒連上";
  if (!cams[0].alive) return "鏡頭 A 沒連上";
  if (!cams[1].alive) return "鏡頭 B 沒連上";
  return "";
}

// ---- G0's and Grafcet3's conditions ----
static bool canStart() { return startBlock() == ""; }
static bool wheelStalled() { return stalled; }
static bool batteryLow() { return lowBat; }
static bool camerasOk() { return cams[0].alive && cams[1].alive; }

// The car is at (x, y) (planner there, or within 1 cm) and the wheels have stopped. Until 12-07
// moveDone alone counted, so at 3.0 m/s2 the car reached home still moving, the motors were let go
// and it coasted on after the odometry was zeroed (the page then showed about 12, 7 cm and
// -17 deg). The speed loop keeps braking toward the goal while this waits.
// moveDone counts only when (x, y) is the goal the planner drove to: enterIdle() asks atHome()
// after catching or a stop too, and there moveDone may be about a landing point. Before 12-08 only
// homing zeroed the odometry on entering X1, and this keeps it that way.
static bool stoppedAt(float x, float y) {
  float ex = x - odoX, ey = y - odoY;
  bool still = fabsf(wNow[FL]) + fabsf(wNow[FR]) + fabsf(wNow[RL]) + fabsf(wNow[RR]) < 2;
  bool reached = moveDone && goalX == x && goalY == y;
  return still && (reached || sqrtf(ex * ex + ey * ey) < 0.01f);
}
static bool atHome() { return stoppedAt(0, 0); }
static bool atGoal() { return stoppedAt(goalX, goalY); }

// ---- G0's and Grafcet3's actions ----
static void led(uint8_t r, uint8_t g, uint8_t b) {
  static uint32_t last = 0xFFFFFFFF;
  uint32_t v = r << 16 | g << 8 | b;
  if (v == last) return;
  last = v;
  neopixelWrite(PIN_LED, r, g, b);
}
static bool blinkOn() { return (millis() / 250) % 2; }

static void showInit() { led(20, 20, 20); }
static void showIdle() {
  if (batteryOn && vBat < WARN_V && blinkOn()) led(25, 18, 0);
  else led(0, 20, 0);
}
static void showCatching() { led(0, 0, 25); }
static void showJudge() { led(0, 0, blinkOn() ? 25 : 0); }
static void showHoming() { led(0, 18, 18); }
static void showStop() { led(25, 0, 0); }

// X1 starts: motors off; if the car came back home, here is exactly home again.
static void enterIdle() {
  joyActive = false;
  stopDrive();
  if (atHome()) zeroOdometry();
  stalled = false;
  stopCause = STOP_NONE;
}

// Phone drive in X1: stop if the phone has gone quiet (dropped connection).
static void checkPhoneDrive() {
  if (joyActive && millis() - lastJoyMs > JOY_TIMEOUT_MS) {
    joyActive = false;
    stopDrive();
  }
}

// X2 starts: here is home for the throws to come.
static void setHome() {
  joyActive = false;
  stopDrive();
  stalled = false;
  stopCause = STOP_NONE;
  zeroOdometry();
  goalFresh = false;
  if (lookUntil) lookOff();
}

// X31 starts: the 1 kHz loop drives toward goalX, goalY (set by Grafcet2's A24).
static void moveToGoal() { mode = M_MOVE; }

// X5, X6 start: drive back to (0, 0).
static void driveHome() {
  joyActive = false;
  stalled = false;
  setGoal(0, 0);
  mode = M_MOVE;
}

static void motorsOff() { mode = M_IDLE; }

static void reportNotStarted() { Log.printf("not started: %s\n", startBlock().c_str()); }
static void reportStop() { Log.printf("STOPPED: %s\n", stopReason().c_str()); }
static void reportStep(int k) { Log.printf("G0: X%d %s\n", k, stepName()); }

// ---- BOOT key: 30 ms debounce, held 0.8 s = long press (design doc 5.3) ----
static void readButton() {
  static bool stable = true, lastRaw = true;
  static uint32_t changed = 0, pressedAt = 0;
  static bool longSent = false;
  bool raw = digitalRead(PIN_BOOT);           // high = released
  if (raw != lastRaw) { lastRaw = raw; changed = millis(); }
  if (millis() - changed < 30 || raw == stable) {
    if (!stable && !longSent && millis() - pressedAt >= 800) { btnLong = true; longSent = true; }
    return;
  }
  stable = raw;
  if (!stable) { pressedAt = millis(); longSent = false; }
  else if (!longSent) btnShort = true;
}

// ---- commands (serial and phone); returns a short reply ----
static String statusLine() {
  char b[200];
  snprintf(b, sizeof b, "%s  V %.2f%s  cams A %s B %s  x %.1f y %.1f cm  throws %u  caught %u missed %u",
           stepName(), vBat, batteryOn ? "" : " (switch off)", cams[0].alive ? "ok" : "--",
           cams[1].alive ? "ok" : "--", odoX * 100, odoY * 100, lastThrow.no, caught, missed);
  return b;
}

static String command(String line) {
  line.trim();
  if (!line.length()) return "";
  char c = line[0];
  String rest = line.substring(1);
  rest.trim();
  float a = rest.toFloat(), b = 0;
  int sp = rest.indexOf(' ');
  if (sp > 0) b = rest.substring(sp + 1).toFloat();
  int i = constrain((int)a, 0, NW - 1);
  // 'A <command>', 'B <command>', 'AB <command>': to the XIAOs (trash_detect's commands, 12-07)
  if (line.startsWith("AB ")) return sendCamCommand(3, line.substring(3));
  if (line.startsWith("A ")) return sendCamCommand(1, rest);
  if (line.startsWith("B ")) return sendCamCommand(2, rest);
  if (strchr("cwxmvjd", c)) {
    if (!X[X1_IDLE]) return "only in IDLE";
    if (lowBat) return "low battery";
  }
  switch (c) {
    case 'C': {
      if (X[X5_HOMING] || X[X6_HOMING_IDLE]) return "回原位中，到了再開始";
      if (!X[X1_IDLE] && !X[X7_STOP] && !X[X0_INIT]) return "已經在接罐子";
      if (X[X0_INIT]) return "開機中，稍等一秒";
      String why = startBlock();
      if (why.length()) return "不能開始：" + why;
      reqCatch = true;
      return "開始接罐子，這裡設為原位";
    }
    case 'I':
      if (X[X1_IDLE]) { joyActive = false; stopDrive(); return "已停止移動"; }
      reqIdle = true;
      return "回到待機";
    case 'H': reqHome = true; return "home";
    case 'S': reqStop = true; return "stop";
    case 'R':
      if (!X[X7_STOP]) return "不在停止狀態";
      if (lowBat) return "電池電壓太低：關掉電池開關、充電後再打開";
      reqReset = true;
      return "已解除，回到待機";
    case 'X':
      resetThrows();
      caught = missed = markedThrow = 0;
      return "丟擲紀錄和接住次數已歸零";
    case 'Y': case 'N':
      if (!lastThrow.no || markedThrow == lastThrow.no) return "nothing to mark";
      markedThrow = lastThrow.no;
      (c == 'Y' ? caught : missed)++;
      return c == 'Y' ? "caught" : "missed";
    case 'c': checkWheels(); return "wheel check done (see serial)";
    case 'w':
      for (int k = 0; k < NW; k++) wheelRef[k] = 0;
      wheelRef[i] = b * 2 * PI / 60; stalled = false; mode = M_WHEEL;
      return String(NAMES[i]) + " at " + String(b, 0) + " rpm";
    case 'd':   // fixed duty on one wheel until 's', no speed loop and no stall check: for
                // measuring the IN pins at the TB6612 with the battery switch off (12-02)
      for (int k = 0; k < NW; k++) rawDuty[k] = 0;
      rawDuty[i] = constrain(b, -0.5f, 0.5f); mode = M_RAW;
      return String(NAMES[i]) + " duty " + String(rawDuty[i], 2) + " until s";
    case 'x': motDir[i] = -motDir[i]; encSign[i] = -encSign[i]; saveSigns(); printSettings(); return "flipped";
    case 'm': moveTest(a, b); return "moved, end x " + String(odoX * 100, 1) + " y " + String(odoY * 100, 1) + " cm";
    case 'v': joyActive = false; cmdVx = a; cmdVy = b; odoTh = 0; stalled = false; mode = M_VEL; return "driving";
    case 'j':
      if (!joyActive || mode != M_VEL) odoTh = 0;
      cmdVx = constrain(a, -0.8f, 0.8f); cmdVy = constrain(b, -0.8f, 0.8f);
      stalled = false; joyActive = true; lastJoyMs = millis(); mode = M_VEL;
      return "";
    case 's': joyActive = false; if (X[X1_IDLE]) stopDrive(); else reqIdle = true; return "stopped";
    case 'z': if (!X[X1_IDLE]) return "only in IDLE"; zeroOdometry(); return "here is home";
    case 'e': strafeScale = a; strafeYaw = b; printSettings(); return "ok";
    case 't': if (a >= 0) kTheta = a; printSettings(); return "ok";
    case 'a': if (a > 0) accel = a; printSettings(); return "ok";
    case 'u': if (a > 0) vMax = a; printSettings(); return "ok";
    case 'g': kp = a; ki = b; printSettings(); return "ok";
    case 'f': kv = a; ks = b; printSettings(); return "ok";
    case 'i': iLim = constrain(a, 0.1f, 1.2f); printSettings(); return "ok";
    case 'b': if (a > 6) vBat = a; printSettings(); return "ok";
    case 'k': if (a > 6 && a < 13) vCut = a; lowCount = 0; printSettings(); return "ok";
    case 'o': return "x " + String(odoX * 100, 1) + " y " + String(odoY * 100, 1) + " cm  heading " + String(odoTh * 180 / PI, 1) + " deg";
    case 'p': printSettings(); return "settings printed";
    case 'q': return statusLine();
    case 'L': return lookCheck();
  }
  return "commands: C I H S R Y N X z p o q | IDLE: c w x m v j d s | a u g f i b k";
}

#include "web.h"

void setup() {
  Serial.begin(115200);
  Serial.setTxBufferSize(4096);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  X[X0_INIT] = X[X20_WAIT] = X[X30_WAIT] = true;   // the initial steps (before the vision task)
  led(20, 20, 20);
  driveSetup();
  visionSetup();
  webSetup();
  delay(300);
  Log.printf("car: G0 in INIT; Wi-Fi \"%s\", open http://%s/\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  printSettings();
}

void loop() {
  static uint32_t lastAdc = 0;
  if (Serial.available()) {
    String r = command(Serial.readStringUntil('\n'));
    if (r.length()) Log.println(r);
  }
  if (millis() - lastAdc >= 100) { lastAdc = millis(); readBattery(); }
  readButton();
  lookTimeout();
  grafcet0();
  action0();
  webLoop();
  delay(2);
}
