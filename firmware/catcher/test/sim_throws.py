"""Synthetic throws seen by the two calibrated cameras, for fit_test.cpp (design doc 5.5, 11).

Same throws as sim/sim_e2e.py (2 m +- 0.3, +-15 deg, release 0.6 m above the rim, apex 1.1 m +- 0.3,
landing within 50 cm of the bin), seen by cameras with the calibrated intrinsics (E07) at the
nominal pose of firmware/catcher/cameras.h. Each frame: 29.6 fps with a random phase per camera,
0.7 px centroid noise, 10 % missed, the first 2 visible frames not reported (trash_detect starts a
track after 2 smooth steps), BLOB available 27 ms after capture (E06). Calibration error: each
camera's true orientation is off by --calib deg (normal, per axis) from the one the fit uses.
--rs: rolling shutter, ms from the top row to the bottom row; the fit takes every row as captured
at mid-frame (where Delta was measured), so rows away from the middle get the wrong time.

    uv run --no-project --with numpy python sim_throws.py \
        [--n 500] [--calib 0.5] [--rs 0] [--seed 1]

Writes throws.csv (throw, cam, t_capture, t_available, u, v; t = 0 at release) and truth.csv
(throw, x_land, y_land, t_land) next to this file.
"""

import argparse
import json
from pathlib import Path

import numpy as np

G = 9.81
HERE = Path(__file__).resolve().parent
CAL = HERE.parents[2] / "calibration/images/2026-11-11"
FPS, W, H, SPX, MISS, SKIP, LATENCY = 29.6, 240, 176, 0.7, 0.10, 2, 0.027
BASELINE, TILT, X_BAR, Z_BAR = 0.273, 45.0, 0.175, -0.315  # as cameras.h (measured 12-03)


def rot(ax, ay, az):
    cx, sx, cy, sy, cz, sz = np.cos(ax), np.sin(ax), np.cos(ay), np.sin(ay), np.cos(az), np.sin(az)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def pose(y):
    a = np.radians(TILT)
    fwd, right = np.array([np.cos(a), 0, np.sin(a)]), np.array([0, -1.0, 0])
    return np.c_[right, np.cross(fwd, right), fwd], np.array([X_BAR, y, Z_BAR])


def project(K, dist, R, c, p):
    """World point -> distorted pixel (OpenCV model), or None if behind the camera."""
    pc = R.T @ (p - c)
    if pc[2] <= 0:
        return None
    x, y = pc[0] / pc[2], pc[1] / pc[2]
    # The polynomial only holds inside the calibrated field: far outside it, it folds points back
    # into the image. Drop anything whose undistorted position is well outside the frame.
    if abs(x) > 1.2 * (W / 2) / K[0][0] or abs(y) > 1.2 * (H / 2) / K[1][1]:
        return None
    k1, k2, p1, p2, k3 = dist
    r2 = x * x + y * y
    radial = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
    xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return K[0][0] * xd + K[0][2], K[1][1] * yd + K[1][2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=500)
    ap.add_argument("--calib", type=float, default=0.5, help="orientation error per axis, deg")
    ap.add_argument("--rs", type=float, default=0.0, help="rolling shutter top to bottom, ms")
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)

    cams = []
    for name, y in (("A", BASELINE / 2), ("B", -BASELINE / 2)):
        j = json.loads((CAL / f"{name}_intrinsics.json").read_text())
        # E07 calibrated on mirrored frames; cameras.h uses the same lens unmirrored (12-03)
        K, dist = [row[:] for row in j["K"]], list(j["dist"])
        K[0][2] = W - 1 - K[0][2]
        dist[3] = -dist[3]
        R, c = pose(y)
        cams.append((K, dist, R, c))

    rows, truth = [], []
    for i in range(args.n):
        D = 2.0 + rng.uniform(-0.3, 0.3)
        ang = np.radians(rng.uniform(-15, 15))
        p0 = np.array([D * np.cos(ang), D * np.sin(ang), 0.6 + rng.uniform(-0.1, 0.1)])
        apex = 1.1 + rng.uniform(-0.3, 0.3)
        vz = np.sqrt(2 * G * (apex - p0[2]))
        T = (vz + np.sqrt(vz ** 2 + 2 * G * p0[2])) / G
        r, th = 0.5 * np.sqrt(rng.uniform()), rng.uniform(0, 2 * np.pi)
        land = np.array([r * np.cos(th), r * np.sin(th)])
        vxy = (land - p0[:2]) / T
        truth.append((i, land[0], land[1], T))

        def ball(t):
            return np.array([p0[0] + vxy[0] * t, p0[1] + vxy[1] * t,
                             p0[2] + vz * t - G * t * t / 2])

        for ci, (K, dist, R, c) in enumerate(cams):
            R_true = rot(*np.radians(rng.normal(0, args.calib, 3))) @ R
            tf, seen = rng.uniform(0, 1 / FPS), 0
            while tf < T:
                uv = project(K, dist, R_true, c, ball(tf))
                if uv is not None:
                    # rolling shutter: the row is captured off mid-frame; iterate once on the row
                    dt = args.rs / 1000 * (uv[1] / H - 0.5)
                    uv = project(K, dist, R_true, c, ball(tf + dt)) or uv
                if uv is not None and 0 <= uv[0] < W and 0 <= uv[1] < H:
                    seen += 1
                    if seen > SKIP and rng.random() > MISS:
                        u, v = uv[0] + rng.normal(0, SPX), uv[1] + rng.normal(0, SPX)
                        rows.append((i, ci, tf, tf + LATENCY, u, v))
                tf += 1 / FPS

    with open(HERE / "throws.csv", "w") as f:
        f.write("throw,cam,t_capture,t_available,u,v\n")
        for r in rows:
            f.write("%d,%d,%.6f,%.6f,%.3f,%.3f\n" % r)
    with open(HERE / "truth.csv", "w") as f:
        f.write("throw,x_land,y_land,t_land\n")
        for t in truth:
            f.write("%d,%.5f,%.5f,%.5f\n" % t)
    print(f"{args.n} throws, {len(rows)} observations, calib {args.calib} deg, "
          f"rolling shutter {args.rs} ms")


if __name__ == "__main__":
    main()
