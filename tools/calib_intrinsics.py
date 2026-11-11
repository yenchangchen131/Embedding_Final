"""Intrinsic calibration of one XIAO camera from images saved by calib_capture.py.

    uv run --no-project --with opencv-python --with numpy python tools/calib_intrinsics.py \
        calibration/images/<date>/A --square 28.0 [--board 9x6] [--skip 039.png ...]

--square is the square size measured on the printed board, in mm. Prints the focal length,
principal point, distortion and the RMS reprojection error, lists each image's error (retake
the worst ones), and writes <folder>/../<name>_intrinsics.json.
"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--square", type=float, required=True, help="measured square size, mm")
    ap.add_argument("--board", default="9x6", help="squares, columns x rows (default 9x6)")
    ap.add_argument("--skip", nargs="*", default=[], help="images to leave out, e.g. 039.png")
    args = ap.parse_args()

    cols, rows = map(int, args.board.split("x"))
    board = (cols - 1, rows - 1)
    obj = np.zeros((board[0] * board[1], 3), np.float32)
    obj[:, :2] = np.mgrid[0:board[0], 0:board[1]].T.reshape(-1, 2) * args.square

    folder = Path(args.folder)
    names, objs, imgs, size = [], [], [], None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
    for p in sorted(folder.glob("*.png")):
        if p.name in args.skip:
            print(f"{p.name}: left out (--skip)")
            continue
        img = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
        size = img.shape[::-1]
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        ok, corners = cv2.findChessboardCorners(img, board, flags=flags)
        if not ok:
            print(f"{p.name}: no corners, skipped")
            continue
        corners = cv2.cornerSubPix(img, corners, (3, 3), (-1, -1), crit)
        names.append(p.name)
        objs.append(obj)
        imgs.append(corners)
    if len(names) < 8:
        raise SystemExit(f"only {len(names)} usable images; take at least 10-15")

    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(objs, imgs, size, None, None)
    print(f"\n{len(names)} images, {size[0]}x{size[1]}, RMS {rms:.3f} px")
    print(f"fx {K[0, 0]:.1f}  fy {K[1, 1]:.1f}  cx {K[0, 2]:.1f}  cy {K[1, 2]:.1f}")
    print("dist k1 k2 p1 p2 k3:", " ".join(f"{d:.4f}" for d in dist.ravel()))
    fov = [2 * np.degrees(np.arctan(s / 2 / f)) for s, f in zip(size, (K[0, 0], K[1, 1]))]
    print(f"field of view {fov[0]:.1f} x {fov[1]:.1f} deg")

    print("\nper image (px):")
    for name, o, i, r, t in zip(names, objs, imgs, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, dist)
        # corners may come back as (N, 2) or (N, 1, 2); compare them flat
        err = np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, axis=1)))
        print(f"  {name}  {err:.3f}  distance {np.linalg.norm(t) / 10:.0f} cm")

    out = folder.parent / f"{folder.name}_intrinsics.json"
    out.write_text(json.dumps({
        "camera": folder.name, "images": names, "skipped": args.skip, "board": args.board,
        "square_mm": args.square,
        "size": list(size), "rms_px": rms, "K": K.tolist(), "dist": dist.ravel().tolist(),
    }, indent=2))
    print(f"\nwrote {out}")


if __name__ == "__main__":
    main()
