"""Fit each camera's tilt, yaw and roll from L-check points (12-07).

Each point: the can's position in the car frame (x forward from the rim center, y left, z up
from the rim, metres) and the unmirrored (u, v) each camera reported for it. The intrinsics and
camera centers are those in firmware/car/cameras.h. With one or two points only tilt and yaw
are fitted (roll 0).
  uv run --no-project --with numpy --with scipy python tools/fit_cam_pose.py points.json [--no-roll]
points.json: [{"p": [x, y, z], "A": [u, v], "B": [u, v]}, ...]
"""
import json, sys
import numpy as np
from scipy.optimize import least_squares

CAMS = {  # fx fy cx cy k1 k2 p1 p2 k3 (unmirrored, as in cameras.h), center
    "A": ([138.9326, 136.3249, 121.5550, 83.8453, -0.116818, 0.148155, -0.001784, -0.003819, -0.082783], [0.175, 0.1365, -0.315]),
    "B": ([134.8461, 132.0717, 120.8994, 81.8601, -0.094376, 0.074354, -0.002350, 0.002398, -0.030995], [0.175, -0.1365, -0.315]),
}

def rot(tilt, yaw, roll):
    """Columns: camera right, down, forward in the car frame (cameras.h setPose, then yaw about
    z and roll about the forward axis)."""
    a = np.radians(tilt)
    fwd = np.array([np.cos(a), 0, np.sin(a)]); right = np.array([0, -1.0, 0])
    down = np.cross(fwd, right)
    r = np.radians(roll)
    right, down = np.cos(r) * right + np.sin(r) * down, -np.sin(r) * right + np.cos(r) * down
    y = np.radians(yaw)
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return Rz @ np.column_stack([right, down, fwd])

def project(k, R, c, p):
    fx, fy, cx, cy, k1, k2, p1, p2, k3 = k
    q = R.T @ (np.asarray(p) - c)
    x, y = q[0] / q[2], q[1] / q[2]
    r2 = x * x + y * y
    rad = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return np.array([fx * xd + cx, fy * yd + cy])

NOROLL = '--no-roll' in sys.argv

def main():
    pts = json.load(open(sys.argv[1]))
    for name, (k, c) in CAMS.items():
        obs = [(p["p"], p[name]) for p in pts if p.get(name)]
        withRoll = len(obs) >= 3 and not NOROLL
        def res(th):
            tilt, yaw, roll = th[0], th[1], th[2] if withRoll else 0.0
            R = rot(tilt, yaw, roll)
            return np.concatenate([project(k, R, np.array(c), p) - np.array(uv) for p, uv in obs])
        th0 = [45, 0, 0] if withRoll else [45, 0]
        before = res([45, 0, 0][:len(th0)])
        s = least_squares(res, th0)
        roll = s.x[2] if withRoll else 0.0
        print(f"{name}: tilt {s.x[0]:.1f} deg, yaw {s.x[1]:+.1f} deg (+ = left), roll {roll:+.1f} deg"
              f"{'' if withRoll else ' (fixed)'}; residual px before {np.abs(before).max():.1f}, after "
              f"{np.abs(s.fun).max():.1f} max, {np.sqrt(np.mean(s.fun ** 2)):.1f} rms, {len(obs)} points")

main()
