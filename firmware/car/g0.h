// G0, the main controller (IDEF0 A0), and Grafcet3, which drives to the landing point (IDEF0 A3);
// design doc 6.2. Controllers only, synthesized as in chapter 4: grafcetN() checks the transitions
// in order (the first that holds fires, only step flags change), then actionN() does what the
// active steps do; an action done once when a step starts uses entered(k), and "t after Xk" uses
// since[k] (steps.h). The conditions and actions they call are the datapath: car.ino, drive.h and
// vision.h on the car, test/sim_charts.cpp on the computer.
//
// G0 (in loop()). Step 2 has two sub-GRAFCETs, Grafcet2 (g2.h, in the vision task) and Grafcet3
// (below, called from action0); G0 leaves step 2 for step 4 when both are in their last steps,
// X24 and X32. Leaving step 2 any way puts both back to their first steps. There is no step 3:
// the sub-GRAFCETs are numbered after IDEF0 A2 and A3.
//   X0 INIT        -> X1  1 s after power-up
//   X1 IDLE        -> X2  start (short press, 'C') and it can start: battery switch on and not
//                         low, both cameras connected
//                  -> X6  home (long press, 'H')
//   X2 CATCH       on entering, here is home (odometry zeroed)
//                  -> X1  short press, 'I'
//                  -> X4  X24 and X32: the throw is over with a landing point, the car stopped there
//   X4 JUDGE       -> X5  1.5 s (the can settles; caught or missed is marked by hand)
//   X5 HOMING      -> X1  at home or 'I' (12-09: wait in IDLE, so picking up the can is not
//                         taken for a throw; start again for the next throw)
//   X6 HOMING      -> X1  at home or 'I' (homing from X1)
//   X7 STOP        -> X2  start when it can start       -> X1  long press or 'R', not on low battery
//   X1, X2, X4, X5, X6 -> X7 on 'S', a stalled wheel or low battery; also a camera lost in X2, and
//   homing longer than 4 s in X5 and X6. Stopping comes first, then 'I', then the rest.
//
// Grafcet3 (in G0's action while X2, as in chapter 4):
//   X30 wait       -> X31  X2 and a new goal from Grafcet2
//                  -> X32  Grafcet2 is done (X24) without having set a goal (landing too far)
//   X31 move       -> X32  Grafcet2 is done and the car has stopped at the goal, or 2 s in X31
//   X32 there      last step; G0 waits for it, then puts Grafcet3 back to X30
//
// Datapath:
//   inputs      btnShort, btnLong, reqCatch, reqIdle, reqHome, reqStop, reqReset (one tick each),
//               goalFresh (Grafcet2 has set a new goal)
//   conditions  canStart(), wheelStalled(), batteryLow(), camerasOk(), atHome(), atGoal()
//   actions     showInit(), showIdle(), showCatching(), showJudge(), showHoming(), showStop(),
//               enterIdle(), checkPhoneDrive(), setHome(), moveToGoal(), driveHome(), motorsOff(),
//               reportNotStarted(), reportStop(), reportStep(k)
#pragma once
#include "steps.h"

// The datapath, defined by the file that includes this one. The inputs (btnShort ... reqReset,
// goalFresh) must be declared before it.
static bool canStart();
static bool wheelStalled();
static bool batteryLow();
static bool camerasOk();
static bool atHome();
static bool atGoal();
static void showInit();
static void showIdle();
static void showCatching();
static void showJudge();
static void showHoming();
static void showStop();
static void enterIdle();
static void checkPhoneDrive();
static void setHome();
static void moveToGoal();
static void driveHome();
static void motorsOff();
static void reportNotStarted();
static void reportStop();
static void reportStep(int k);

#define INIT_MS 1000
#define JUDGE_MS 1500
#define HOME_TIMEOUT_MS 4000
#define MOVE_TIMEOUT_MS 2000

enum StopCause { STOP_NONE, STOP_PRESSED, STOP_STALL, STOP_BATTERY, STOP_CAMERA, STOP_HOME_TIME };
static StopCause stopCause = STOP_NONE;

// ---- conditions made of the inputs ----
static bool startOk() { return (btnShort || reqCatch) && canStart(); }
static bool idleReq() { return btnShort || reqIdle; }
static bool after(int k, uint32_t ms) { return millis() - since[k] >= ms; }

// Stop conditions, keeping the cause for the phone page.
static bool stopAny() {
  if (reqStop) { stopCause = STOP_PRESSED; return true; }
  if (wheelStalled()) { stopCause = STOP_STALL; return true; }
  if (batteryLow()) { stopCause = STOP_BATTERY; return true; }
  return false;
}
static bool stopCatching() {
  if (stopAny()) return true;
  if (!camerasOk()) { stopCause = STOP_CAMERA; return true; }
  return false;
}
static bool stopHoming(int k) {
  if (stopAny()) return true;
  if (after(k, HOME_TIMEOUT_MS)) { stopCause = STOP_HOME_TIME; return true; }
  return false;
}

// ---- Grafcet3 ----
static void rst3() {   // back to the first step (G0 leaves step 2)
  X[X31_MOVE] = X[X32_THERE] = false;
  X[X30_WAIT] = true;
}

static void action3() {
  if (X[X31_MOVE]) {
    if (entered(X31_MOVE)) moveToGoal();   // the planner follows the goal from now on
    goalFresh = false;                      // later goals are taken as they come
  }
}

static void grafcet3() {
  if (X[X30_WAIT] && X[X2_CATCH] && goalFresh) {
    X[X30_WAIT] = false;
    X[X31_MOVE] = true;
  } else if (X[X30_WAIT] && X[X24_DONE] && !goalFresh) {
    X[X30_WAIT] = false;
    X[X32_THERE] = true;
  } else if (X[X31_MOVE] && X[X24_DONE] && (atGoal() || after(X31_MOVE, MOVE_TIMEOUT_MS))) {
    X[X31_MOVE] = false;
    X[X32_THERE] = true;
  }
  action3();
}

// ---- G0 ----
static void grafcet0() {
  if (X[X1_IDLE] && stopAny()) {
    X[X1_IDLE] = false;
    X[X7_STOP] = true;
  } else if (X[X2_CATCH] && stopCatching()) {
    X[X2_CATCH] = false;
    rst3();
    X[X7_STOP] = true;
  } else if (X[X4_JUDGE] && stopAny()) {
    X[X4_JUDGE] = false;
    X[X7_STOP] = true;
  } else if (X[X5_HOMING] && stopHoming(X5_HOMING)) {
    X[X5_HOMING] = false;
    X[X7_STOP] = true;
  } else if (X[X6_HOMING_IDLE] && stopHoming(X6_HOMING_IDLE)) {
    X[X6_HOMING_IDLE] = false;
    X[X7_STOP] = true;
  } else if (X[X0_INIT] && after(X0_INIT, INIT_MS)) {
    X[X0_INIT] = false;
    X[X1_IDLE] = true;
  } else if (X[X1_IDLE] && startOk()) {
    X[X1_IDLE] = false;
    X[X2_CATCH] = true;
  } else if (X[X1_IDLE] && (btnLong || reqHome)) {
    X[X1_IDLE] = false;
    X[X6_HOMING_IDLE] = true;
  } else if (X[X2_CATCH] && idleReq()) {
    X[X2_CATCH] = false;
    rst3();
    X[X1_IDLE] = true;
  } else if (X[X2_CATCH] && X[X24_DONE] && X[X32_THERE]) {
    X[X2_CATCH] = false;
    X[X32_THERE] = false;   // Grafcet3 back to its first step (Grafcet2 does that itself on !X2)
    X[X30_WAIT] = true;
    X[X4_JUDGE] = true;
  } else if (X[X4_JUDGE] && after(X4_JUDGE, JUDGE_MS)) {
    X[X4_JUDGE] = false;
    X[X5_HOMING] = true;
  } else if (X[X5_HOMING] && (atHome() || reqIdle)) {
    X[X5_HOMING] = false;
    X[X1_IDLE] = true;
  } else if (X[X6_HOMING_IDLE] && (atHome() || reqIdle)) {
    X[X6_HOMING_IDLE] = false;
    X[X1_IDLE] = true;
  } else if (X[X7_STOP] && startOk()) {
    X[X7_STOP] = false;
    X[X2_CATCH] = true;
  } else if (X[X7_STOP] && (btnLong || reqReset) && !batteryLow()) {
    X[X7_STOP] = false;
    X[X1_IDLE] = true;
  }
}

static void action0() {
  if (X[X0_INIT]) showInit();
  if (X[X1_IDLE]) {
    if (entered(X1_IDLE)) enterIdle();
    showIdle();
    checkPhoneDrive();
    if ((btnShort || reqCatch) && !canStart()) reportNotStarted();
  }
  if (X[X2_CATCH]) {
    if (entered(X2_CATCH)) setHome();   // here is home for the throws to come
    showCatching();
    grafcet3();                          // Grafcet2 runs in the vision task
  }
  if (X[X4_JUDGE]) showJudge();
  if (X[X5_HOMING] || X[X6_HOMING_IDLE]) {
    if (entered(X5_HOMING) || entered(X6_HOMING_IDLE)) driveHome();
    showHoming();
  }
  if (X[X7_STOP]) {
    if (entered(X7_STOP)) reportStop();
    if ((btnShort || reqCatch) && !canStart()) reportNotStarted();
    showStop();
    motorsOff();
  }
  for (int k = X0_INIT; k <= X7_STOP; k++)
    if (entered(k)) reportStep(k);
  markSteps(X0_INIT, X7_STOP);
  markSteps(X30_WAIT, X32_THERE);
  reqCatch = reqIdle = reqHome = reqStop = reqReset = btnShort = btnLong = false;
}
