// Grafcet2: predict the landing point (IDEF0 A2), a sub-GRAFCET of G0 step 2 (design doc 6.2).
// Controller only, synthesized as in chapter 4: grafcet2() checks the transitions in order (the
// first that holds fires, only step flags change), then action2() does what the active steps do.
// The conditions and actions it calls are the datapath: vision.h on the car, test/sim_charts.cpp
// on the computer.
//
// It runs in the vision task, not in loop(), so a fit never waits for the phone page: once for
// each observation (the event its conditions wait for, obsNew) and once per pass of the task for
// the time-outs. G0 waits for X24 (and X32); when G0 leaves step 2, X24 goes back to X20. A throw
// cut short by a stop or 'I' (G0 leaves step 2 while in X21-X23) is reset to X20 as well, so no
// goal is set outside step 2.
//   X20 wait     -> X21  G0 in step 2, an observation after QUIET_START_MS with nothing seen
//   X21 collect  -> X22  enough rays: MIN_OBS in all, MIN_PER_CAM from each camera
//                -> X23  the throw is over: nothing seen for QUIET_END_MS, or MAX_THROW_MS
//   X22 fit      -> X23  the throw is over
//   X23 record   -> X24  there was a fit       -> X20  no fit (G0 keeps catching)
//   X24 done     -> X20  G0 has left step 2
// Datapath:
//   inputs      obsNew, obsQuiet (the observation and whether it follows a quiet spell)
//   conditions  enoughRays(), throwOver(), fitOk()
//   actions     startThrow(), a22AddRay() (A22), a23Fit() (A23, which calls A24), recordThrow()
#pragma once
#include "steps.h"

static void action2() {
  if (X[X21_COLLECT]) {
    if (entered(X21_COLLECT)) startThrow();
    if (obsNew) a22AddRay();
  }
  if (X[X22_FIT]) {
    bool added = obsNew && a22AddRay();
    if (added || entered(X22_FIT)) a23Fit();   // on entering, fit the rays collected in X21
  }
  if (entered(X23_RECORD)) recordThrow();
  markSteps(X20_WAIT, X24_DONE);
}

static void grafcet2() {
  if (!X[X2_CATCH] && (X[X21_COLLECT] || X[X22_FIT] || X[X23_RECORD])) {   // reset
    X[X21_COLLECT] = X[X22_FIT] = X[X23_RECORD] = false;
    X[X20_WAIT] = true;
  } else if (X[X20_WAIT] && X[X2_CATCH] && obsNew && obsQuiet) {
    X[X20_WAIT] = false;
    X[X21_COLLECT] = true;
  } else if (X[X21_COLLECT] && enoughRays()) {
    X[X21_COLLECT] = false;
    X[X22_FIT] = true;
  } else if (X[X21_COLLECT] && throwOver()) {
    X[X21_COLLECT] = false;
    X[X23_RECORD] = true;
  } else if (X[X22_FIT] && throwOver()) {
    X[X22_FIT] = false;
    X[X23_RECORD] = true;
  } else if (X[X23_RECORD] && fitOk()) {
    X[X23_RECORD] = false;
    X[X24_DONE] = true;
  } else if (X[X23_RECORD] && !fitOk()) {
    X[X23_RECORD] = false;
    X[X20_WAIT] = true;
  } else if (X[X24_DONE] && !X[X2_CATCH]) {
    X[X24_DONE] = false;
    X[X20_WAIT] = true;
  }
  action2();
}
