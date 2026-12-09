"""Capture checkerboard images from the XIAOs over Wi-Fi for calibration (design doc 3.3).

Polls http://<address>/snap (trash_detect: one raw 240x176 grayscale frame) from each camera,
shows them side by side with the corners it finds, and saves a set when Space is pressed. With
two cameras both are fetched together, so hold the board still while saving a stereo pair.

    uv run --no-project --with opencv-python --with numpy python tools/calib_capture.py \
        --cam A=192.168.10.53 --cam B=192.168.10.45 [--board 9x6] [--out calibration/images/<date>]

With --auto each camera saves on its own when the board is found, has held still for two frames
and is not where a saved board already was (for intrinsics, one person holding the board, 12-09).
Every save prints which ninths of the frame (3 x 3, rows top to bottom) have a corner yet.

Keys: Space save, q quit. The outlines of the boards already saved are drawn in blue, to see which
parts of the frame still need one. Images go to <out>/<cam>/NNN.png (the same NNN for one set).
A frame is saved even when no corners are found; calib_intrinsics.py skips those.

Wi-Fi on the XIAOs is off by default since 12-02: send 'W' over each XIAO's USB serial first
(it restarts and prints its address; the address changes, so read it there), and 'W' again after.
"""

import argparse
import datetime
import re
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent


def snap(addr):
    """One frame as (gray image, frame number), or (None, None)."""
    try:
        data = urllib.request.urlopen(f"http://{addr}/snap", timeout=2).read()
    except OSError:
        return None, None
    m = re.match(rb"P5\n# frame (\d+)\n(\d+) (\d+)\n255\n", data)
    if not m:
        return None, None
    w, h = int(m[2]), int(m[3])
    img = np.frombuffer(data[m.end():m.end() + w * h], np.uint8).reshape(h, w)
    return img, int(m[1])


def find(img, board):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, corners = cv2.findChessboardCorners(img, board, flags=flags)
    return corners if ok else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", action="append", required=True, help="NAME=address, e.g. A=192.168.10.53")
    ap.add_argument("--board", default="9x6", help="squares, columns x rows (default 9x6)")
    ap.add_argument("--auto", action="store_true", help="save each camera by itself when still and new")
    ap.add_argument("--out", default=f"calibration/images/{datetime.date.today()}")
    args = ap.parse_args()

    cams = dict(c.split("=", 1) for c in args.cam)
    cols, rows = map(int, args.board.split("x"))
    board = (cols - 1, rows - 1)  # inner corners
    out = ROOT / args.out
    for name in cams:
        (out / name).mkdir(parents=True, exist_ok=True)
    n = len(list((out / next(iter(cams))).glob("*.png")))
    print(f"saving to {out}, starting at {n:03d}; Space save, q quit")

    saved = {name: [] for name in cams}  # outlines of the boards saved so far, drawn on the preview
    pool = ThreadPoolExecutor(len(cams))
    prev = {name: None for name in cams}   # corners in the previous frame (--auto)
    kept = {name: [] for name in cams}     # corners of the saved boards (--auto)
    count = {name: len(list((out / name).glob("*.png"))) for name in cams}
    cover = {name: np.zeros((3, 3), int) for name in cams}

    def autosave(name, img, c):
        c = c.reshape(-1, 2)
        if prev[name] is None or np.abs(c - prev[name]).max() > 0.7:
            return
        if any(np.linalg.norm(c - k, axis=1).mean() < 12 for k in kept[name]):
            return
        kept[name].append(c.copy())
        cv2.imwrite(str(out / name / f"{count[name]:03d}.png"), img)
        ends = [0, board[0] - 1, len(c) - 1, len(c) - board[0]]
        saved[name].append(c[ends].astype(np.int32))
        for u, v in c:
            cover[name][min(int(v * 3 / 176), 2), min(int(u * 3 / 240), 2)] += 1
        grid = " / ".join("".join("#" if x else "." for x in row) for row in cover[name])
        print(f"{name} {count[name]:03d} saved, {len(kept[name])} this run, coverage {grid}", flush=True)
        count[name] += 1

    while True:
        shots = dict(zip(cams, pool.map(snap, cams.values())))
        tiles = []
        for name, (img, frame) in shots.items():
            if img is None:
                tile = np.zeros((176, 240, 3), np.uint8)
                cv2.putText(tile, f"{name}: no frame", (10, 90), 0, 0.6, (0, 0, 255), 1)
            else:
                tile = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
                for quad in saved[name]:
                    cv2.polylines(tile, [quad], True, (255, 160, 0), 1)
                corners = find(img, board)
                if corners is not None:
                    cv2.drawChessboardCorners(tile, board, corners, True)
                    if args.auto:
                        autosave(name, img, corners)
                prev[name] = None if corners is None else corners.reshape(-1, 2)
                label = f"{name} #{frame} {'OK' if corners is not None else '--'}"
                cv2.putText(tile, label, (5, 15), 0, 0.45, (0, 255, 0), 1)
            tiles.append(cv2.resize(tile, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST))
        cv2.imshow("calib_capture", np.hstack(tiles))
        key = cv2.waitKey(30) & 0xFF
        if key == ord("q"):
            break
        if key == ord(" "):
            if any(img is None for img, _ in shots.values()):
                print("not saved: a camera gave no frame")
                continue
            for name, (img, frame) in shots.items():
                cv2.imwrite(str(out / name / f"{n:03d}.png"), img)
            found = {}
            for k, (img, _) in shots.items():
                c = find(img, board)
                found[k] = c is not None
                if c is not None:
                    c = c.reshape(-1, 2)
                    ends = [0, board[0] - 1, len(c) - 1, len(c) - board[0]]
                    saved[k].append(c[ends].astype(np.int32))
            frames = {k: v[1] for k, v in shots.items()}
            print(f"{n:03d} saved, corners {found}, frames {frames}")
            n += 1
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
