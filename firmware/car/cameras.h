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
// together with the third: A 39.6 / +1.4, B 43.1 / -2.7 (residual 2.0 and 4.2 px rms). The fourth
// point's height was 21 cm, not 31 (typo); with it corrected and a fifth point (115 cm ahead,
// 30 cm right, 21 cm above the rim), three points fit tilt / yaw / roll: A 37.3 / +2.7 / -5.0,
// B 40.8 / -2.8 / +0.8, residual 2.2 and 2.1 px rms. 12-09, after B's D3 pin was pressed back (B's
// points were about 9 px off in u): the can on a fixed stand at three points (135 cm ahead at
// the center and 30 cm left, 9 cm above the rim; 122 cm ahead, 70 cm right, 36 cm above) fit
// A 38.2 / +4.5 / -5.5, B 39.3 / +0.9 / +1.4, residual 1.6 and 0.9 px rms
// (results/2026-12-09_L_points.json; a hand-held point 60 cm right was left out). A fourth
// point near the frame edge (135 cm ahead, 62 cm left) came out 22 cm short, so the intrinsics
// were redone with the cameras on the car (12-09, 35 and 31 images, more of the corners, RMS
// 0.14 and 0.12 px, calibration/images/2026-12-09/) and the four stand points fit again:
// A 37.7 / +2.8 / -4.6, B 38.9 / +0.8 / +1.9 (residual 3.6 and 4.4 px rms, every point within
// 10 cm). 12-09 afternoon B's D3 was pressed again and B tipped down: two stand points
// (122 cm ahead 70 right 36 up; 135 ahead center 9 up) fit B 36.6 / +0.9 with roll kept at
// +1.9 (1.0 px rms); A unchanged. A third point (135 ahead, 70 left, 11 up) and all three
// fit both again: A 36.9 / +4.7 / -7.7, B 36.1 / +1.4 / -0.6 (1.0 and 0.8 px rms), the three
// points computed back within 2 cm. Throws then had 44-51 mm fit residuals and B dropped out
// again; B was pressed and held in place and four stand points, one high (135 ahead, center,
// 54 above the rim), fit A 37.3 / +4.5 / -7.9, B 38.7 / +1.9 / -0.6 (1.2 and 1.1 px rms; each
// point left out comes back within 6 cm). Then A's D2 was pressed, A hung and was restarted,
// and A tipped up: the same four points fit A 34.4 / +2.8 / -6.3, B 39.5 / +2.2 / +0.1 (0.8 and
// 0.7 px rms; each point left out comes back within 5 cm). Used now.
// Delta: capture -> frame pulse, from the LED test (E06), measured with the LED mid-frame.
// Mirror: the XIAOs' frames are mirrored left to right (12-03 L check: with A on the left, a ball
// between the cameras showed left of center in A and right of center in B). The main board flips
// u back with unmirrorU() as soon as a BLOB arrives. E07 calibrated on the mirrored frames, so the
// intrinsics below (12-09 since then, same conversion) are E07's with cx -> 239 - cx and p2 -> -p2 (the same lens seen unmirrored).
#pragma once
#include "stereo_fit.h"

namespace camcfg {

constexpr float FRAME_W = 240;
inline float unmirrorU(float u) { return FRAME_W - 1 - u; }

constexpr float BASELINE = 0.273f, TILT_DEG = 45.0f, X_BAR = 0.175f, Z_BAR = -0.315f;
constexpr float TILT_A_DEG = 34.4f, YAW_A_DEG = 2.8f, ROLL_A_DEG = -6.3f;
constexpr float TILT_B_DEG = 39.5f, YAW_B_DEG = 2.2f, ROLL_B_DEG = 0.1f;

// Camera looking toward the thrower (+x), tilted up by tiltDeg, rolled by rollDeg about its own
// axis (+ turns the image's right edge down), then turned left by yawDeg
// (tools/fit_cam_pose.py uses the same order).
inline void setPose(fit::Camera &k, float x, float y, float z, float tiltDeg, float yawDeg = 0,
                    float rollDeg = 0) {
  float a = tiltDeg * (float)M_PI / 180, b = yawDeg * (float)M_PI / 180, r = rollDeg * (float)M_PI / 180;
  fit::Vec3 f0 = {cosf(a), 0, sinf(a)}, r0 = {0, -1, 0};
  fit::Vec3 d0 = fit::cross(f0, r0);
  fit::Vec3 r1 = r0 * cosf(r) + d0 * sinf(r), d1 = d0 * cosf(r) - r0 * sinf(r);
  auto turn = [&](fit::Vec3 v) { return fit::Vec3{v.x * cosf(b) - v.y * sinf(b), v.x * sinf(b) + v.y * cosf(b), v.z}; };
  fit::Vec3 fwd = turn(f0), right = turn(r1), down = turn(d1);
  fit::Vec3 col[3] = {right, down, fwd};
  for (int j = 0; j < 3; j++) {
    k.R[0][j] = col[j].x;
    k.R[1][j] = col[j].y;
    k.R[2][j] = col[j].z;
  }
  k.c = {x, y, z};
}

inline fit::Camera cameraA(float tiltDeg = TILT_A_DEG, float yawDeg = YAW_A_DEG,
                           float rollDeg = ROLL_A_DEG) {
  fit::Camera k = {137.8260f, 134.7081f, 122.8124f, 85.8236f,
                   -0.104854f, 0.111167f, 0.000572f, -0.001712f, -0.054699f};
  setPose(k, X_BAR, BASELINE / 2, Z_BAR, tiltDeg, yawDeg, rollDeg);
  return k;
}

inline fit::Camera cameraB(float tiltDeg = TILT_B_DEG, float yawDeg = YAW_B_DEG,
                           float rollDeg = ROLL_B_DEG) {
  fit::Camera k = {137.1957f, 134.0887f, 117.3636f, 82.7181f,
                   -0.089953f, 0.077945f, -0.000076f, -0.004286f, -0.033468f};
  setPose(k, X_BAR, -BASELINE / 2, Z_BAR, tiltDeg, yawDeg, rollDeg);
  return k;
}

constexpr float DELTA_A_S = 0.0192f, DELTA_B_S = 0.0199f;

}  // namespace camcfg
