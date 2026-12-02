// Copy of firmware/catcher/stereo_fit.h (Arduino only compiles files inside the sketch folder).
// Change both, or the bench tests and the car disagree; tools/check_copies.sh compares them.
// Landing-point fit from the two cameras (design doc 5.5). Plain C++ with no Arduino calls, so
// the same file runs on the main board and in the desktop test (test/fit_test.cpp).
//
// Each observation is a ray in world coordinates (camera center c, unit direction d, capture
// time t). The ball follows p(tau) = p0 + v0*tau + g*tau^2/2 with tau = t - t0 and g known, so
// 6 unknowns. "The ball is on the ray" gives two equations per ray, linear in p0 and v0:
//   e_k . (p0 + v0*tau) = e_k . (c - g*tau^2/2),  k = 1, 2,  e_1, e_2 perpendicular to d.
// They are summed into 6x6 normal equations and solved by Cholesky, in two passes: the first
// with equal weights, the second weighting each ray by 1/(range * angular noise)^2 with the
// range taken from the first pass (a ray's residual is a distance, which grows with range).
//
// World: origin at the bin center at rim height, x toward the thrower, y left, z up (5.5).
// Camera: OpenCV's, x right, y down, z forward; R's columns are those axes in world coordinates.
#pragma once
#include <math.h>
#include <stdint.h>

namespace fit {

constexpr float G = 9.81f;

struct Vec3 {
  float x, y, z;
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline Vec3 unit(Vec3 a) { return a * (1.0f / sqrtf(dot(a, a))); }

// One camera: intrinsics from tools/calib_intrinsics.py (OpenCV model, 5 distortion terms) and
// its pose on the car from the stereo calibration.
struct Camera {
  float fx, fy, cx, cy;
  float k1, k2, p1, p2, k3;
  float R[3][3];  // columns: camera x, y, z in world (car) coordinates
  Vec3 c;         // camera center, m
};

// Normalized (x, y) -> distorted normalized (xd, yd), OpenCV's model.
inline void distort(const Camera &k, float x, float y, float &xd, float &yd) {
  float r2 = x * x + y * y;
  float radial = 1 + r2 * (k.k1 + r2 * (k.k2 + r2 * k.k3));
  xd = x * radial + 2 * k.p1 * x * y + k.p2 * (r2 + 2 * x * x);
  yd = y * radial + k.p1 * (r2 + 2 * y * y) + 2 * k.p2 * x * y;
}

// Pixel (u, v) -> undistorted normalized coordinates, by Newton's method with a numeric
// Jacobian. OpenCV's fixed-point iteration does not converge in camera A's corners (0.6 px off
// after 10 rounds, 8 px after 20). Newton gets within 0.05 px everywhere except the extreme
// lower-right corner of A, which the fitted polynomial cannot reach (it peaks at a distorted
// radius of 1.079; that corner is 1.101), 4 of 10,560 test points.
inline void undistort(const Camera &k, float u, float v, float &x, float &y) {
  float xd = (u - k.cx) / k.fx, yd = (v - k.cy) / k.fy;
  x = xd;
  y = yd;
  const float h = 1e-3f;
  for (int i = 0; i < 6; i++) {
    float fx, fy, ax, ay, bx, by;
    distort(k, x, y, fx, fy);
    distort(k, x + h, y, ax, ay);
    distort(k, x, y + h, bx, by);
    float j11 = (ax - fx) / h, j21 = (ay - fy) / h, j12 = (bx - fx) / h, j22 = (by - fy) / h;
    float ex = fx - xd, ey = fy - yd, det = j11 * j22 - j12 * j21;
    x -= (j22 * ex - j12 * ey) / det;
    y -= (j11 * ey - j21 * ex) / det;
  }
}

// Pixel -> unit direction in world coordinates.
inline Vec3 ray(const Camera &k, float u, float v) {
  float x, y;
  undistort(k, u, v, x, y);
  return unit({k.R[0][0] * x + k.R[0][1] * y + k.R[0][2],
               k.R[1][0] * x + k.R[1][1] * y + k.R[1][2],
               k.R[2][0] * x + k.R[2][1] * y + k.R[2][2]});
}

struct Obs {
  float t;  // capture time, s (any origin; the fit subtracts the first one)
  Vec3 c, d;
  uint8_t cam;
};

struct Result {
  bool ok;
  Vec3 p0, v0;    // at t0 (the first observation's time)
  float t0;
  float tLand;    // capture-time clock, when the ball comes down to zLand
  float xLand, yLand;
  float rmsMm;    // weighted fit's RMS distance from the rays, mm
};

class ParabolaFit {
 public:
  static constexpr int MAX_OBS = 96;
  float sigmaRad = 0.006f;  // angular noise per ray: about 0.7 px / 130 px + calibration
  float zLand = 0.0f;       // landing height (rim), m

  void clear() { n_ = 0; camMask_ = 0; }
  int size() const { return n_; }
  uint8_t cameras() const { return camMask_; }  // bit i set: camera i has an observation
  const Obs &obs(int i) const { return obs_[i]; }

  bool add(const Obs &o) {
    if (n_ == MAX_OBS) return false;
    obs_[n_++] = o;
    camMask_ |= 1 << o.cam;
    return true;
  }

  Result solve() const {
    Result r = {};
    if (n_ < 3) return r;
    float t0 = obs_[0].t;
    float q[6];
    bool have = false;
    for (int pass = 0; pass < 2; pass++) {
      float A[6][6] = {}, b[6] = {};
      for (int i = 0; i < n_; i++) {
        const Obs &o = obs_[i];
        float tau = o.t - t0;
        float range = 2.0f;
        if (have) {
          Vec3 p = at(q, tau);
          range = sqrtf(dot(p - o.c, p - o.c));
          if (range < 0.2f) range = 0.2f;
        }
        float w = 1.0f / (range * sigmaRad);
        w *= w;
        Vec3 e[2];
        basis(o.d, e[0], e[1]);
        for (const Vec3 &ek : e) {
          float row[6] = {ek.x, ek.y, ek.z, ek.x * tau, ek.y * tau, ek.z * tau};
          float rhs = dot(ek, o.c) + ek.z * 0.5f * G * tau * tau;
          for (int a = 0; a < 6; a++) {
            b[a] += w * row[a] * rhs;
            for (int c = 0; c <= a; c++) A[a][c] += w * row[a] * row[c];
          }
        }
      }
      if (!cholesky(A, b, q)) return r;
      have = true;
    }
    r.p0 = {q[0], q[1], q[2]};
    r.v0 = {q[3], q[4], q[5]};
    r.t0 = t0;
    // descending root of z(tau) = zLand
    float disc = r.v0.z * r.v0.z + 2 * G * (r.p0.z - zLand);
    if (disc < 0) return r;
    float tau = (r.v0.z + sqrtf(disc)) / G;
    r.tLand = t0 + tau;
    r.xLand = r.p0.x + r.v0.x * tau;
    r.yLand = r.p0.y + r.v0.y * tau;
    float sum = 0;
    for (int i = 0; i < n_; i++) {
      Vec3 p = at(q, obs_[i].t - t0) - obs_[i].c;
      Vec3 off = p - obs_[i].d * dot(p, obs_[i].d);
      sum += dot(off, off);
    }
    r.rmsMm = sqrtf(sum / n_) * 1000;
    r.ok = true;
    return r;
  }

 private:
  Obs obs_[MAX_OBS];
  int n_ = 0;
  uint8_t camMask_ = 0;

  static Vec3 at(const float q[6], float tau) {
    return {q[0] + q[3] * tau, q[1] + q[4] * tau, q[2] + q[5] * tau - 0.5f * G * tau * tau};
  }

  static void basis(Vec3 d, Vec3 &e1, Vec3 &e2) {
    Vec3 a = fabsf(d.x) < 0.9f ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    e1 = unit(cross(d, a));
    e2 = cross(d, e1);
  }

  // A is symmetric, only its lower triangle filled. Solves A q = b; false if not positive definite
  // (too few rays, or all from one direction).
  static bool cholesky(float A[6][6], const float b[6], float q[6]) {
    float L[6][6] = {};
    for (int i = 0; i < 6; i++)
      for (int j = 0; j <= i; j++) {
        float s = A[i][j];
        for (int k = 0; k < j; k++) s -= L[i][k] * L[j][k];
        if (i == j) {
          if (s <= 1e-9f * (A[i][i] + 1e-12f)) return false;
          L[i][i] = sqrtf(s);
        } else {
          L[i][j] = s / L[j][j];
        }
      }
    float y[6];
    for (int i = 0; i < 6; i++) {
      float s = b[i];
      for (int k = 0; k < i; k++) s -= L[i][k] * y[k];
      y[i] = s / L[i][i];
    }
    for (int i = 5; i >= 0; i--) {
      float s = y[i];
      for (int k = i + 1; k < 6; k++) s -= L[k][i] * q[k];
      q[i] = s / L[i][i];
    }
    return true;
  }
};

}  // namespace fit
