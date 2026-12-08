// Step flags of the three charts on the main board (design doc 6.2), indexed by the step numbers
// of the drawings, so X[24] is step 24 of Grafcet2:
//   G0        steps 0-7 (no 3)  g0.h, in loop()
//   Grafcet2  steps 20-24       g2.h, in the vision task
//   Grafcet3  steps 30-32       g0.h, called from G0's action
// Grafcet2 and Grafcet3 are both sub-GRAFCETs of G0 step 2 (catching); their numbers follow IDEF0
// A2 and A3, so G0 has no step 3. Each chart writes only its own flags, except that G0 resets
// Grafcet3 (same task, chapter 4). Across the two tasks G0 only reads X[24] and Grafcet2 only
// reads X[2].
#pragma once
#include <Arduino.h>

enum {
  X0_INIT = 0, X1_IDLE = 1, X2_CATCH = 2, X4_JUDGE = 4, X5_HOMING = 5, X6_HOMING_IDLE = 6,
  X7_STOP = 7,
  X20_WAIT = 20, X21_COLLECT = 21, X22_FIT = 22, X23_RECORD = 23, X24_DONE = 24,
  X30_WAIT = 30, X31_MOVE = 31, X32_THERE = 32,
  NX = 33
};

static volatile bool X[NX];
// Flags as they were at the end of the last tick, and when each step last became active, for the
// actions done once when a step starts and for conditions like "1.5 s after X4".
static bool Xold[NX];
static uint32_t since[NX];

static bool entered(int k) { return X[k] && !Xold[k]; }

// Called after a chart's actions, for its own steps.
static void markSteps(int from, int to) {
  for (int k = from; k <= to; k++) {
    if (X[k] && !Xold[k]) since[k] = millis();
    Xold[k] = X[k];
  }
}
