"""Live view of the main board's landing predictions (firmware/catcher).

Reads the main board's serial output and draws, for the current or last throw:
  left:  top view (x toward the thrower, y left): cameras, the bin, each predicted landing point
         (darker = later), the last one large;
  right: side view (x, z): the last fitted parabola, the rim height and the cameras.
Every line is also echoed to the terminal and saved to firmware/catcher/results/<date>_<time>.txt.
It holds the serial port, so close any monitor on it first. Keys in the window: q quit.

    uv run --no-project --with pyserial --with matplotlib python tools/catch_view.py \
        [--port /dev/cu.usbserial-1110]
"""

import argparse
import datetime
import re
import threading
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import serial

ROOT = Path(__file__).resolve().parent.parent
G = 9.81
CAMS = {"A": (0.18, 0.15, 0.05), "B": (0.18, -0.15, 0.05)}  # cameras.h nominal positions
BIN_R = 0.175

FIT = re.compile(r"t\s+(\d+) ms\s+n\s+(\d+)\s+land x\s+(-?[\d.]+) y\s+(-?[\d.]+) cm at\s+(-?\d+) ms"
                 r".*?\((\d+) us\)\s+p0 (\S+) (\S+) (\S+) v0 (\S+) (\S+) (\S+)")


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.throw = None
        self.fits = []  # (x, y, p0, v0, tLand)
        self.ended = ""
        self.us = []


def reader(port, st, log):
    s = serial.Serial(port, 115200, timeout=0.2)
    buf = b""
    while True:
        buf += s.read(4096)
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            line = raw.decode(errors="replace").rstrip("\r")
            stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
            log.write(f"{stamp} {line}\n")
            log.flush()
            if not line.startswith("obs,"):
                print(line, flush=True)
            with st.lock:
                m = re.match(r"== throw (\d+) started", line)
                if m:
                    st.throw, st.fits, st.ended = int(m[1]), [], ""
                    continue
                m = FIT.match(line)
                if m:
                    v = [float(x) for x in m.groups()]
                    st.fits.append((v[2] / 100, v[3] / 100, np.array(v[6:9]), np.array(v[9:12]),
                                    v[4] / 1000))
                    st.us.append(v[5])
                    continue
                if line.startswith("== throw") and "ended" in line:
                    st.ended = line[3:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/cu.usbserial-1110")
    args = ap.parse_args()

    out = ROOT / "firmware/catcher/results"
    out.mkdir(parents=True, exist_ok=True)
    path = out / datetime.datetime.now().strftime("%Y-%m-%d_%H%M.txt")
    log = open(path, "a")
    print(f"logging to {path}")
    st = State()
    threading.Thread(target=reader, args=(args.port, st, log), daemon=True).start()

    plt.rcParams["font.size"] = 11
    fig, (top, side) = plt.subplots(1, 2, figsize=(12, 6))
    fig.canvas.mpl_connect("key_press_event", lambda e: e.key == "q" and plt.close(fig))
    while plt.fignum_exists(fig.number):
        with st.lock:
            fits, throw, ended, us = list(st.fits), st.throw, st.ended, list(st.us)
        top.cla()
        side.cla()
        # top view: x up the page (toward the thrower), y to the left
        top.add_patch(plt.Circle((0, 0), BIN_R * 100, fill=False, color="gray", lw=2))
        for name, (x, y, _) in CAMS.items():
            top.plot(-y * 100, x * 100, "s", color="tab:blue")
            top.annotate(name, (-y * 100, x * 100), textcoords="offset points", xytext=(6, -4))
        for i, (x, y, *_rest) in enumerate(fits):
            a = 0.25 + 0.75 * (i + 1) / len(fits)
            top.plot(-y * 100, x * 100, "o", color=(0.85, 0.2, 0.1, a), ms=5)
        if fits:
            x, y = fits[-1][:2]
            top.plot(-y * 100, x * 100, "o", color="tab:red", ms=14, mfc="none", mew=2)
            top.set_title(f"throw {throw}: last landing x {x*100:.0f} y {y*100:.0f} cm "
                          f"({len(fits)} fits)")
        else:
            top.set_title(f"throw {throw}: waiting for a fit" if throw else "waiting for a throw")
        top.set_xlim(-150, 150)
        top.set_ylim(-100, 250)
        top.set_aspect("equal")
        top.set_xlabel("← left   y (cm)   right →")
        top.set_ylabel("x (cm), toward the thrower ↑")
        top.grid(alpha=0.3)
        # side view
        side.axhline(0, color="gray", lw=1)
        for name, (x, _, z) in CAMS.items():
            side.plot(x * 100, z * 100, "s", color="tab:blue")
        if fits:
            _, _, p0, v0, tl = fits[-1]
            tau = np.linspace(-0.2, max(tl, 0.1) + 0.05, 200)
            px = p0[0] + v0[0] * tau
            pz = p0[2] + v0[2] * tau - G * tau ** 2 / 2
            side.plot(px * 100, pz * 100, color="tab:red")
            side.plot(p0[0] * 100, p0[2] * 100, "o", color="tab:red")
        side.set_xlim(-100, 300)
        side.set_ylim(-50, 200)
        side.set_aspect("equal")
        side.set_xlabel("x (cm), toward the thrower →")
        side.set_ylabel("height above the rim (cm)")
        side.set_title(ended or (f"fit time {np.median(us):.0f} us (median)" if us else ""))
        side.grid(alpha=0.3)
        plt.pause(0.1)
    log.close()


if __name__ == "__main__":
    main()
