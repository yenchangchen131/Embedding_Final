// Desktop simulation of the main board's controllers: G0 and Grafcet3 (g0.h) and Grafcet2 (g2.h),
// the same files the car runs, against a simple model of the car and the two cameras.
// Every millisecond: the car model moves, the vision task gets the observations due and runs
// Grafcet2 once per observation and once per pass; every 2 ms loop() runs G0 (and Grafcet3 in its
// action). Each scenario is a list of timed inputs and checks the order in which G0's steps start
// and the steps all three charts end in.
//
//   cd firmware/car && c++ -std=c++17 -O1 -Wall -Itest/host -o test/sim_charts test/sim_charts.cpp
//   test/sim_charts            # every scenario, step changes and PASS / FAIL
//   test/sim_charts -q         # results only
#include <stdio.h>
#include <string.h>

#include <functional>
#include <string>
#include <vector>

#include "Arduino.h"

// ---- simulated clock ----
static uint32_t nowMs = 0;
uint32_t millis() { return nowMs; }

// ---- inputs of G0 (true for one tick, cleared by action0) and the goal mailbox ----
static bool reqCatch, reqIdle, reqHome, reqStop, reqReset;
static bool btnShort, btnLong;
static bool goalFresh = false;

// ---- model of the car (odometry frame) ----
struct Car {
  double x = 0, y = 0;       // m
  double gx = 0, gy = 0;     // goal
  bool move = false;         // mode M_MOVE (else motors off)
  double speed = 0.8;        // m/s, about 30 cm in 0.5 s (E12)
  bool blocked = false;      // cannot move (homing time-out scenario)
  bool wobble = false;       // never settles (Grafcet3 time-out scenario)
  uint32_t lastMoved = 0;    // ms
} car;
static bool camOk[2] = {true, true};
static bool batteryOn = true, lowBat = false, stalled = false;

static void carStep() {
  if (!car.move || car.blocked) return;
  double ex = car.gx - car.x, ey = car.gy - car.y, d = sqrt(ex * ex + ey * ey);
  double stepM = car.speed * 0.001;
  if (car.wobble) {           // circles 3 cm around the goal
    double a = nowMs * 0.01;
    car.x = car.gx + 0.03 * cos(a);
    car.y = car.gy + 0.03 * sin(a);
    car.lastMoved = nowMs;
    return;
  }
  if (d < 0.0005) return;
  if (d <= stepM) { car.x = car.gx; car.y = car.gy; }
  else { car.x += ex / d * stepM; car.y += ey / d * stepM; }
  car.lastMoved = nowMs;
}
static bool carStill() { return nowMs - car.lastMoved >= 10; }
static bool carAt(double x, double y) { return carStill() && hypot(x - car.x, y - car.y) < 0.01; }

// ---- Grafcet2's datapath (the real one is in vision.h) ----
struct ThrowPlan {
  double gx = 0.3, gy = 0.1;   // landing point the fit finds
  bool fitFails = false;       // the fit never converges
} plan;
static bool obsNew = false, obsQuiet = false;
static int obsCam = 0;
static bool seenAny = false;
static uint32_t lastSeenMs = 0, throwStartMs = 0;
static int nRays = 0, perCamN[2];
static bool fitGood = false;
static int throwNo = 0, goalsSet = 0;
static std::vector<std::string> notes;

static void note(const std::string &s) { notes.push_back(std::to_string(nowMs) + " ms  " + s); }

static void startThrow() {
  throwStartMs = nowMs;
  nRays = perCamN[0] = perCamN[1] = 0;
  fitGood = false;
  throwNo++;
}
static bool a22AddRay() {
  if (nRays >= 40) return false;
  nRays++;
  perCamN[obsCam]++;
  return true;
}
static void a23Fit() {
  if (plan.fitFails) return;
  fitGood = true;
  double gx = plan.gx, gy = plan.gy, d = hypot(gx, gy);
  if (d > 1.0) return;                           // A24: too far, not a goal
  if (d > 0.6) { gx *= 0.6 / d; gy *= 0.6 / d; }  // kept within reach
  car.gx = gx;
  car.gy = gy;
  goalFresh = true;
  goalsSet++;
}
static void recordThrow() {
  char b[96];
  snprintf(b, sizeof b, "throw %d over: %d rays (A %d, B %d), %s", throwNo, nRays, perCamN[0],
           perCamN[1], fitGood ? "fit" : "no fit");
  note(b);
}
static bool throwOver() { return nowMs - lastSeenMs > 230 || nowMs - throwStartMs > 1500; }
static bool enoughRays() { return nRays >= 4 && perCamN[0] >= 2 && perCamN[1] >= 2; }
static bool fitOk() { return fitGood; }

#include "../g2.h"

static void onSeen(int cam) {
  obsQuiet = !seenAny || nowMs - lastSeenMs >= 300;
  lastSeenMs = nowMs;
  seenAny = true;
  obsCam = cam;
  obsNew = true;
  grafcet2();
  obsNew = false;
}

// ---- G0's and Grafcet3's datapath (the real one is in car.ino) ----
#include "../g0.h"

static std::vector<int> g0Order;   // G0 steps in the order they started

static bool canStart() { return batteryOn && !lowBat && camOk[0] && camOk[1]; }
static bool wheelStalled() { return stalled; }
static bool batteryLow() { return lowBat; }
static bool camerasOk() { return camOk[0] && camOk[1]; }
static bool atHome() { return carAt(0, 0); }
static bool atGoal() { return carAt(car.gx, car.gy); }
static void showInit() {}
static void showIdle() {}
static void showCatching() {}
static void showJudge() {}
static void showHoming() {}
static void showStop() {}
static void enterIdle() {
  car.move = false;
  if (atHome()) { car.x = car.y = 0; }
  stalled = false;
  stopCause = STOP_NONE;
}
static void checkPhoneDrive() {}
static void setHome() {
  car.move = false;
  stalled = false;
  stopCause = STOP_NONE;
  car.x = car.y = 0;     // odometry zeroed: here is home
  car.gx = car.gy = 0;
  goalFresh = false;
}
static void moveToGoal() { car.move = true; }
static void driveHome() {
  stalled = false;
  car.gx = car.gy = 0;
  car.move = true;
}
static void motorsOff() { car.move = false; }
static void reportNotStarted() { note("not started"); }
static void reportStop() {
  static const char *why[] = {"", "stop pressed", "a wheel stalled", "battery low",
                              "a camera was lost", "homing timed out"};
  note(std::string("STOPPED: ") + why[stopCause]);
}
static void reportStep(int k) { g0Order.push_back(k); }

// ---- running a scenario ----
struct Event {
  uint32_t t;
  std::function<void()> f;
};

// Observations of one throw: camera A and B alternately every 16.7 ms (each at 30 fps) from t0
// for ms milliseconds; cams = 1 (A only), 2 (B only) or 3 (both).
struct Throw {
  uint32_t t0, ms;
  int cams;
};

static std::string stepsNow(int from, int to) {
  std::string s;
  for (int k = from; k <= to; k++)
    if (X[k]) s += (s.empty() ? "X" : "+X") + std::to_string(k);
  return s.empty() ? "-" : s;
}

static void resetAll() {
  memset((void *)X, 0, sizeof X);
  memset(Xold, 0, sizeof Xold);
  memset(since, 0, sizeof since);
  X[X0_INIT] = X[X20_WAIT] = X[X30_WAIT] = true;
  nowMs = 0;
  reqCatch = reqIdle = reqHome = reqStop = reqReset = btnShort = btnLong = false;
  goalFresh = false;
  car = Car();
  camOk[0] = camOk[1] = true;
  batteryOn = true;
  lowBat = stalled = false;
  plan = ThrowPlan();
  obsNew = obsQuiet = seenAny = false;
  lastSeenMs = throwStartMs = 0;
  nRays = perCamN[0] = perCamN[1] = 0;
  fitGood = false;
  throwNo = goalsSet = 0;
  stopCause = STOP_NONE;
  notes.clear();
  g0Order.clear();
}

struct Scenario {
  const char *name;
  uint32_t endMs;
  std::vector<Throw> throws;
  std::vector<Event> events;
  std::vector<int> expectOrder;   // G0 steps in the order they start
  std::string expectEnd;          // steps at the end: G0 / Grafcet2 / Grafcet3
};

static bool run(const Scenario &sc, bool quiet) {
  resetAll();
  std::string g2Prev = stepsNow(20, 24), g3Prev = stepsNow(30, 32), g0Prev = stepsNow(0, 8);
  std::vector<std::string> trace;
  for (nowMs = 0; nowMs <= sc.endMs; nowMs++) {
    carStep();
    for (const Event &e : sc.events)
      if (e.t == nowMs) e.f();
    // vision task: the observations due this millisecond (frame n of camera A at t0 + 33.3 n ms,
    // of camera B 16.7 ms later), then one pass
    for (const Throw &th : sc.throws)
      for (int cam = 0; cam < 2; cam++) {
        if (!(th.cams & (1 << cam))) continue;
        for (int n = 0;; n++) {
          uint32_t t = th.t0 + (uint32_t)lround(n * 1000.0 / 30 + cam * 500.0 / 30);
          if (t > th.t0 + th.ms || t > nowMs) break;
          if (t == nowMs) onSeen(cam);
        }
      }
    grafcet2();
    if (nowMs % 2 == 0) {   // loop(): about every 2 ms
      grafcet0();
      action0();
    }
    std::string g0 = stepsNow(0, 8), g2 = stepsNow(20, 24), g3 = stepsNow(30, 32);
    if (g0 != g0Prev || g2 != g2Prev || g3 != g3Prev) {
      char b[160];
      snprintf(b, sizeof b, "%6u ms  G0 %-8s G2 %-4s G3 %-4s  car %5.1f, %5.1f cm", nowMs,
               g0.c_str(), g2.c_str(), g3.c_str(), car.x * 100, car.y * 100);
      trace.push_back(b);
      g0Prev = g0;
      g2Prev = g2;
      g3Prev = g3;
    }
  }
  std::string end = stepsNow(0, 8) + " / " + stepsNow(20, 24) + " / " + stepsNow(30, 32);
  bool ok = g0Order == sc.expectOrder && end == sc.expectEnd;
  printf("%s  %s\n", ok ? "PASS" : "FAIL", sc.name);
  if (!quiet || !ok) {
    for (auto &s : trace) printf("    %s\n", s.c_str());
    for (auto &s : notes) printf("    note: %s\n", s.c_str());
    std::string got, want;
    for (int k : g0Order) got += std::to_string(k) + " ";
    for (int k : sc.expectOrder) want += std::to_string(k) + " ";
    printf("    G0 order: %s(expected %s)\n", got.c_str(), want.c_str());
    printf("    end: %s (expected %s)\n\n", end.c_str(), sc.expectEnd.c_str());
  }
  return ok;
}

int main(int argc, char **argv) {
  bool quiet = argc > 1 && !strcmp(argv[1], "-q");
  auto at = [](uint32_t t, std::function<void()> f) { return Event{t, f}; };
  auto press = [](bool *b) { return [b] { *b = true; }; };

  std::vector<Scenario> all = {
      {"1 normal catch: start, a throw seen by both cameras, judge, home, ready again", 6000,
       {{2000, 600, 3}},
       {at(1500, press(&reqCatch))},
       {0, 1, 6, 2, 3, 4, 5, 6, 2, 3},
       "X2+X3 / X20 / X30"},
      {"2 seen by one camera only: no fit, G0 keeps catching", 4000,
       {{2000, 600, 1}},
       {at(1500, press(&reqCatch))},
       {0, 1, 6, 2, 3},
       "X2+X3 / X20 / X30"},
      {"3 landing beyond 1 m: fit but no goal, the car stays, judge and home at once", 5000,
       {{2000, 600, 3}},
       {at(0, [] { plan.gx = 1.5; plan.gy = 0; }), at(1500, press(&reqCatch))},
       {0, 1, 6, 2, 3, 4, 5, 6, 2, 3},
       "X2+X3 / X20 / X30"},
      {"4 a camera lost while catching: STOP; both sub-charts reset; restart when it is back",
       4500,
       {{2000, 600, 3}},
       {at(1500, press(&reqCatch)), at(2300, [] { camOk[1] = false; }),
        at(3000, [] { camOk[1] = true; }), at(3500, press(&reqCatch))},
       {0, 1, 6, 2, 3, 7, 6, 2, 3},
       "X2+X3 / X20 / X30"},
      {"5 'I' in the middle of a throw: back to IDLE, sub-charts reset, no goal after that", 4000,
       {{2000, 600, 3}},
       {at(1500, press(&reqCatch)), at(2200, press(&reqIdle))},
       {0, 1, 6, 2, 3, 1},
       "X1 / X20 / X30"},
      {"6 homing blocked for 4 s: STOP (homing timed out)", 9000,
       {{2000, 600, 3}},
       {at(1500, press(&reqCatch)), at(3000, [] { car.blocked = true; })},
       {0, 1, 6, 2, 3, 4, 5, 7},
       "X7 / X20 / X30"},
      {"7 start with the battery switch off: stays in IDLE and says why", 3000,
       {},
       {at(0, [] { batteryOn = false; }), at(1500, press(&reqCatch))},
       {0, 1},
       "X1 / X20 / X30"},
      {"8 low battery in IDLE: STOP; reset refused while low, accepted after", 5000,
       {},
       {at(1500, [] { lowBat = true; }), at(2500, press(&reqReset)),
        at(3000, [] { lowBat = false; }), at(3500, press(&reqReset))},
       {0, 1, 7, 1},
       "X1 / X20 / X30"},
      {"9 long press in IDLE away from home: X8 drives home, back to IDLE", 4000,
       {},
       {at(1200, [] { car.x = 0.2; car.y = -0.1; }), at(1500, press(&btnLong))},
       {0, 1, 8, 1},
       "X1 / X20 / X30"},
      {"10 the car never settles at the goal: Grafcet3 gives up after 2 s in X31, G0 judges", 6500,
       {{2000, 600, 3}},
       {at(1500, press(&reqCatch)), at(2100, [] { car.wobble = true; }),
        at(4500, [] { car.wobble = false; })},
       {0, 1, 6, 2, 3, 4, 5, 6, 2, 3},
       "X2+X3 / X20 / X30"},
      {"11 something moving in view from before the start: ignored; the throw after 300 ms quiet counts",
       6000,
       {{1200, 600, 1}, {2500, 600, 3}},
       {at(1500, press(&reqCatch))},
       {0, 1, 6, 2, 3, 4, 5, 6, 2, 3},
       "X2+X3 / X20 / X30"},
      {"12 a wheel stalls while moving to the goal: STOP", 4000,
       {{2000, 600, 3}},
       {at(1500, press(&reqCatch)), at(2150, [] { stalled = true; })},
       {0, 1, 6, 2, 3, 7},
       "X7 / X20 / X30"},
  };
  int pass = 0;
  for (auto &sc : all) pass += run(sc, quiet);
  printf("%d of %zu scenarios passed\n", pass, all.size());
  return pass == (int)all.size() ? 0 : 1;
}
