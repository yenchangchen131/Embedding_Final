// Copy of firmware/catcher/cameras.h (Arduino only compiles files inside the sketch folder).
// Change both, or the bench tests and the car disagree; tools/check_copies.sh compares them.
// The two cameras' parameters (design doc 3.3, 5.1, 5.5).
// Intrinsics: calibration/images/2026-11-11/{A,B}_intrinsics.json (E07), 240x176.
// Pose: measured with a tape on 12-03 until the stereo calibration replaces it: both at the front
// corners of the base plate, lens centers 27.3 cm apart, 17.5 cm in front of the rim center,
// 7.5 cm above the floor with the rim at 39 cm (so 31.5 cm below the rim), both tilted up about
// 45 deg (phone level read about 50, a taped point on 12-03 suggested about 42; 45 until the
// stereo calibration). A is on the car's left (+y).
// 12-07: after the cameras were knocked, one hand-held L-check point (can 125 cm ahead of the rim
// center, on the center line, 11 cm above the rim; tools/fit_cam_pose.py, roll fixed at 0) gave
// A tilt 44.4, yaw +5.4 (outward) and B tilt 37.1, yaw -1.1 (outward). Used until fixed points
// are measured; with one point these are rough.
// Then the cameras were re-aimed by hand; a second hand-held point (120 cm ahead, center line,
// 11 cm above the rim) gave A tilt 37.7, yaw +3.0 and B tilt 36.3, yaw +0.9. Aimed a little
// higher again; a third point (125 cm ahead, center line, 11 cm above the rim) gave A 39.1 / +2.3
// and B 41.6 / -1.0. With a fourth point (115 cm ahead, 30 cm left, 31 cm above the rim) fitted
// together with the third: A 39.6 / +1.4, B 43.1 / -2.7 (residual 2.0 and 4.2 px rms), used now.
// Delta: capture -> frame pulse, from the LED test (E06), measured with the LED mid-frame.
// Mirror: the XIAOs' frames are mirrored left to right (12-03 L check: with A on the left, a ball
// between the cameras showed left of center in A and right of center in B). The main board flips
// u back with unmirrorU() as soon as a BLOB arrives. E07 calibrated on the mirrored frames, so the
// intrinsics below are E07's with cx -> 239 - cx and p2 -> -p2 (the same lens seen unmirrored).
#pragma once
#include "stereo_fit.h"

namespace camcfg {

constexpr float FRAME_W = 240;
inline float unmirrorU(float u) { return FRAME_W - 1 - u; }

constexpr float BASELINE = 0.273f, TILT_DEG = 45.0f, X_BAR = 0.175f, Z_BAR = -0.315f;
constexpr float TILT_A_DEG = 39.6f, YAW_A_DEG = 1.4f, TILT_B_DEG = 43.1f, YAW_B_DEG = -2.7f;

// Camera looking toward the thrower (+x), tilted up by tiltDeg, turned left by yawDeg, no roll.
inline void setPose(fit::Camera &k, float x, float y, float z, float tiltDeg, float yawDeg = 0) {
  float a = tiltDeg * (float)M_PI / 180, b = yawDeg * (float)M_PI / 180;
  fit::Vec3 fwd = {cosf(a) * cosf(b), cosf(a) * sinf(b), sinf(a)}, right = {sinf(b), -cosf(b), 0};
  fit::Vec3 down = fit::cross(fwd, right);
  fit::Vec3 col[3] = {right, down, fwd};
  for (int j = 0; j < 3; j++) {
    k.R[0][j] = col[j].x;
    k.R[1][j] = col[j].y;
    k.R[2][j] = col[j].z;
  }
  k.c = {x, y, z};
}

inline fit::Camera cameraA(float tiltDeg = TILT_A_DEG, float yawDeg = YAW_A_DEG) {
  fit::Camera k = {138.9326f, 136.3249f, 121.5550f, 83.8453f,
                   -0.116818f, 0.148155f, -0.001784f, -0.003819f, -0.082783f};
  setPose(k, X_BAR, BASELINE / 2, Z_BAR, tiltDeg, yawDeg);
  return k;
}

inline fit::Camera cameraB(float tiltDeg = TILT_B_DEG, float yawDeg = YAW_B_DEG) {
  fit::Camera k = {134.8461f, 132.0717f, 120.8994f, 81.8601f,
                   -0.094376f, 0.074354f, -0.002350f, 0.002398f, -0.030995f};
  setPose(k, X_BAR, -BASELINE / 2, Z_BAR, tiltDeg, yawDeg);
  return k;
}

constexpr float DELTA_A_S = 0.0192f, DELTA_B_S = 0.0199f;

}  // namespace camcfg
