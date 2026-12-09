// Grafcet1 on each XIAO: find the thrown can and report it (IDEF0 A1); design doc 6.2.
// Controller only, synthesized as in chapter 4: grafcet1() checks the transitions in order (the
// first that holds fires, only step flags change), then action1() does what the active step does.
// loop() is the while (1) that calls grafcet1(). The conditions and actions are the datapath in
// trash_detect.ino. It runs on its own board: the main board does not start it, it only receives
// the frame pulses and BLOB packets.
//   X10 init           -> X11  the camera started (camReady)
//   X11 grab a frame   -> X12  a frame came (frameReady())   -> X15  no frame
//   X12 frame pulse    -> X13  =1
//   X13 find the can   -> X14  =1
//   X14 send the BLOB, adjust the exposure -> X11  =1
//   X15 note the error -> X11  =1
// Each action is one call that finishes, so =1 is enough after it (chapter 4); the wait for the
// next frame is inside the grab of X11 (esp_camera_fb_get returns when a frame is ready).
// Datapath:
//   conditions  camReady, frameReady()
//   actions     readCommands(), a11Grab(), a12Pulse(), a13FindCan(), a14Send(), adjustExposure(),
//               noteGrabError()
#pragma once

enum { X10_INIT = 10, X11_GRAB = 11, X12_PULSE = 12, X13_FIND = 13, X14_SEND = 14,
       X15_ERROR = 15, NX = 16 };
static bool X[NX];

// Initial situation: only X10 active (setup() calls it once).
static void rst1() {
  for (int k = 0; k < NX; k++) X[k] = false;
  X[X10_INIT] = true;
}

static void action1() {
  if (X[X10_INIT]) readCommands();   // commands still work if the camera did not start
  if (X[X11_GRAB]) {
    readCommands();
    a11Grab();
  }
  if (X[X12_PULSE]) a12Pulse();
  if (X[X13_FIND]) a13FindCan();
  if (X[X14_SEND]) {
    a14Send();
    adjustExposure();   // 12-09: auto exposure, only between throws
  }
  if (X[X15_ERROR]) noteGrabError();
}

static void grafcet1() {
  if (X[X10_INIT] && camReady) {
    X[X10_INIT] = false;
    X[X11_GRAB] = true;
  } else if (X[X11_GRAB] && frameReady()) {
    X[X11_GRAB] = false;
    X[X12_PULSE] = true;
  } else if (X[X11_GRAB] && !frameReady()) {
    X[X11_GRAB] = false;
    X[X15_ERROR] = true;
  } else if (X[X12_PULSE]) {
    X[X12_PULSE] = false;
    X[X13_FIND] = true;
  } else if (X[X13_FIND]) {
    X[X13_FIND] = false;
    X[X14_SEND] = true;
  } else if (X[X14_SEND]) {
    X[X14_SEND] = false;
    X[X11_GRAB] = true;
  } else if (X[X15_ERROR]) {
    X[X15_ERROR] = false;
    X[X11_GRAB] = true;
  }
  action1();
}
