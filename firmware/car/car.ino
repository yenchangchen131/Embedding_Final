// ESP32-S3-DevKitM-1: the whole car. Cameras -> landing point -> the base drives the bin there,
// then back home (design doc 2.3, 5.2-5.7). Status and control from a phone over the board's own
// Wi-Fi (design doc 5.3, the "optional" web page), from the BOOT key and LED, or from the serial
// monitor (115200).
// Board: ESP32S3 Dev Module.
//
//   drive.h   1 kHz control loop, planner, odometry, pose history (from firmware/base_test)
//   vision.h  both cameras, throws, the fit; moves the goal while armed (from firmware/catcher)
//   web.h     Wi-Fi access point and the phone page; /l reads the serial output (log.h)
//   car.ino   main chart G0 (design doc 5.3, 6.2), commands, BOOT key, LED, battery
//
// G0, written as in chapter 4 (one flag per step, transitions then actions):
//   X0 INIT      white    1 s after power-up -> X1
//   X1 IDLE      green    motors off; manual commands allowed (wheel check, moves, phone drive)
//                         start (short press, 'C') -> X2 if both cameras are connected:
//                         here becomes home (odometry zeroed)
//                         home (long press, 'H') -> X4, back to X1 there
//   X2 CATCHING  blue     each fit of a throw moves the goal; the throw ends -> X3 (no fit: stay)
//                         short press, 'I' -> X1
//   X3 JUDGE     blue blinking  1.5 s for the ball to settle, mark caught or missed ('Y', 'N')
//                         -> X4
//   X4 HOMING    cyan     back to (0, 0), odometry zeroed there -> X2 (or X1 if it came from X1)
//   X5 STOP      red      motors off; from any step on 'S', a stalled wheel, low battery, or a
//                         camera lost while catching. Start (short press, 'C') -> X2 straight away
//                         if it can start (here becomes home); long press or 'R' -> X1.
//                         Neither on low battery: charge, then power up again.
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
#include "drive.h"
#include "vision.h"

#define PIN_LED 48
#define PIN_BOOT 0
#define JUDGE_MS 1500
#define HOME_TIMEOUT_MS 4000
#define JOY_TIMEOUT_MS 500
#define WARN_V 10.5f

enum { X0_INIT, X1_IDLE, X2_CATCH, X3_JUDGE, X4_HOME, X5_STOP, NSTEP };
static bool X[NSTEP] = {true};
static const char *STEP_NAME[NSTEP] = {"INIT", "IDLE", "CATCHING", "JUDGE", "HOMING", "STOP"};
static uint32_t stepSince = 0;
static bool homeToCatch = false;           // X4 returns to X2 (true) or X1
static String stopReason = "";

// requests from commands and the BOOT key, consumed by the transitions
static bool reqCatch, reqIdle, reqHome, reqStop, reqReset;
static bool btnShort, btnLong;

// phone drive
static bool joyActive = false;
static uint32_t lastJoyMs = 0;

// catch count, marked by hand from the phone or 'Y' / 'N'
static uint32_t caught = 0, missed = 0, markedThrow = 0;

static int step() {
  for (int i = 0; i < NSTEP; i++) if (X[i]) return i;
  return X0_INIT;
}

static bool camsOk() { return cams[0].alive && cams[1].alive; }

// Why catching cannot start now; empty if it can.
static String startBlock() {
  if (lowBat) return "電池電壓太低：關掉電池開關、充電後再打開";
  if (!batteryOn) return "電池開關沒開";
  if (!cams[0].alive && !cams[1].alive) return "鏡頭 A、B 都沒連上";
  if (!cams[0].alive) return "鏡頭 A 沒連上";
  if (!cams[1].alive) return "鏡頭 B 沒連上";
  return "";
}

static void go(int from, int to) {
  X[from] = false;
  X[to] = true;
  stepSince = millis();
  Log.printf("G0: %s -> %s\n", STEP_NAME[from], STEP_NAME[to]);
}

// ---- transition conditions ----
static bool tStop() {
  if (X[X5_STOP]) return false;
  if (reqStop) { stopReason = "stop pressed"; return true; }
  if (stalled) { stopReason = "a wheel stalled"; return true; }
  if (lowBat) { stopReason = "battery under " + String(vCut, 1) + " V (clears at 11.0 V or with the switch off)"; return true; }
  if (X[X2_CATCH] && !camsOk()) { stopReason = "a camera was lost"; return true; }
  if (X[X4_HOME] && millis() - stepSince > HOME_TIMEOUT_MS) { stopReason = "homing timed out"; return true; }
  return false;
}
static bool t01() { return X[X0_INIT] && millis() - stepSince >= 1000; }
static bool t12() { return X[X1_IDLE] && (btnShort || reqCatch) && startBlock() == ""; }
static bool t14() { return X[X1_IDLE] && (btnLong || reqHome); }
static bool t21() { return X[X2_CATCH] && (btnShort || reqIdle); }
static bool t23() { return X[X2_CATCH] && throwEnded && lastThrow.fitted; }
static bool t34() { return X[X3_JUDGE] && millis() - stepSince >= JUDGE_MS; }
// Home once the planner is there (or within 1 cm) and the wheels have stopped. Until 12-07 moveDone
// alone counted, so at 3.0 m/s2 the car reached home still moving, the motors were let go and it
// coasted on after the odometry was zeroed (the page then showed about 12, 7 cm and -17 deg).
// The speed loop keeps braking toward (0, 0) while this waits.
static bool atHome() {
  float d = sqrtf(odoX * odoX + odoY * odoY);
  bool still = fabsf(wNow[FL]) + fabsf(wNow[FR]) + fabsf(wNow[RL]) + fabsf(wNow[RR]) < 2;
  return still && (moveDone || d < 0.01f);
}
static bool t42() { return X[X4_HOME] && atHome() && homeToCatch; }
static bool t41() { return X[X4_HOME] && ((atHome() && !homeToCatch) || reqIdle); }
static bool t52() { return X[X5_STOP] && (btnShort || reqCatch) && startBlock() == ""; }
static bool t51() { return X[X5_STOP] && (btnLong || reqReset) && !lowBat; }

// Entering CATCHING from IDLE or STOP: here becomes home.
static void enterCatch(int from) {
  joyActive = false;
  stopDrive();
  stalled = false;
  stopReason = "";
  zeroOdometry();
  if (lookUntil) lookOff();
  throwEnded = false;
  goalFresh = false;
  armed = true;
  go(from, X2_CATCH);
}

// ---- G0 transitions ----
static void grafcet0() {
  int s = step();
  if (tStop()) {
    armed = false;
    stopDrive();
    go(s, X5_STOP);
    Log.printf("STOPPED: %s\n", stopReason.c_str());
  } else if (t01()) {
    go(X0_INIT, X1_IDLE);
  } else if (t12()) {
    enterCatch(X1_IDLE);
  } else if (t14()) {
    joyActive = false;
    homeToCatch = false;
    setGoal(0, 0);
    stalled = false;
    mode = M_MOVE;
    go(X1_IDLE, X4_HOME);
  } else if (t21()) {
    armed = false;
    stopDrive();
    go(X2_CATCH, X1_IDLE);
  } else if (t23()) {
    armed = false;
    throwEnded = false;
    go(X2_CATCH, X3_JUDGE);
  } else if (t34()) {
    homeToCatch = true;
    setGoal(0, 0);
    mode = M_MOVE;
    go(X3_JUDGE, X4_HOME);
  } else if (t42()) {
    stopDrive();
    zeroOdometry();
    throwEnded = false;
    goalFresh = false;
    armed = true;
    go(X4_HOME, X2_CATCH);
  } else if (t41()) {
    stopDrive();
    if (atHome()) zeroOdometry();
    go(X4_HOME, X1_IDLE);
  } else if (t52()) {
    enterCatch(X5_STOP);
  } else if (t51()) {
    stalled = false;
    stopReason = "";
    go(X5_STOP, X1_IDLE);
  }
  if ((X[X1_IDLE] || X[X5_STOP]) && (btnShort || reqCatch))
    Log.printf("not started: %s\n", startBlock().c_str());
  if (X[X2_CATCH] && throwEnded && !lastThrow.fitted) throwEnded = false;   // a throw with no fit: stay armed
  reqCatch = reqIdle = reqHome = reqStop = reqReset = btnShort = btnLong = false;
}

// ---- G0 actions ----
static void led(uint8_t r, uint8_t g, uint8_t b) {
  static uint32_t last = 0xFFFFFFFF;
  uint32_t v = r << 16 | g << 8 | b;
  if (v == last) return;
  last = v;
  neopixelWrite(PIN_LED, r, g, b);
}

static void action0() {
  bool blink = (millis() / 250) % 2;
  if (X[X0_INIT]) led(20, 20, 20);
  if (X[X1_IDLE]) {
    if (batteryOn && vBat < WARN_V && blink) led(25, 18, 0);
    else led(0, 20, 0);
    if (joyActive && millis() - lastJoyMs > JOY_TIMEOUT_MS) {   // phone went quiet: stop
      joyActive = false;
      stopDrive();
    }
  }
  if (X[X2_CATCH]) {
    led(0, 0, 25);
    if (goalFresh) { goalFresh = false; stalled = false; mode = M_MOVE; }
  }
  if (X[X3_JUDGE]) led(0, 0, blink ? 25 : 0);
  if (X[X4_HOME]) led(0, 18, 18);
  if (X[X5_STOP]) { led(25, 0, 0); mode = M_IDLE; }
}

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
           STEP_NAME[step()], vBat, batteryOn ? "" : " (switch off)", cams[0].alive ? "ok" : "--",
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
      if (X[X2_CATCH] || X[X3_JUDGE] || X[X4_HOME]) return "已經在接球";
      if (X[X0_INIT]) return "開機中，稍等一秒";
      String why = startBlock();
      if (why.length()) return "不能開始：" + why;
      reqCatch = true;
      return "開始接球，這裡設為原位";
    }
    case 'I':
      if (X[X1_IDLE]) { joyActive = false; stopDrive(); return "已停止移動"; }
      reqIdle = true;
      return "回到待機";
    case 'H': reqHome = true; return "home";
    case 'S': reqStop = true; return "stop";
    case 'R':
      if (!X[X5_STOP]) return "不在停止狀態";
      if (lowBat) return "電池電壓太低：關掉電池開關、充電後再打開";
      reqReset = true;
      return "已解除，回到待機";
    case 'X':
      resetThrows();
      caught = missed = markedThrow = 0;
      return "丟球紀錄和接住次數已歸零";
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
  led(20, 20, 20);
  driveSetup();
  visionSetup();
  webSetup();
  stepSince = millis();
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
