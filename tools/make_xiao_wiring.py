"""XIAO A/B to the main board: which XIAO pin goes to which hole of the 5-hole socket.

Output: mechanical/xiao_wiring.png
Run: uv run --no-project --with matplotlib python tools/make_xiao_wiring.py

XIAO ESP32S3 pins, seen from the component side with USB-C at the top:
left D0..D6 top to bottom, right 5V, GND, 3V3, D10, D9, D8, D7.
TX is D3 since 12-02 (was D6).
Socket order and GPIOs: tools/make_mainboard_layout.py (XIAO dict), design doc 4.5.
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, Rectangle

OUT = Path(__file__).resolve().parent.parent / "mechanical" / "xiao_wiring.png"
FONT_FILE = "/Library/Fonts/Arial Unicode.ttf"
font_manager.fontManager.addfont(FONT_FILE)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT_FILE).get_name()

LEFT = ["D0", "D1", "D2", "D3", "D4", "D5", "D6"]
RIGHT = ["5V", "GND", "3V3", "D10", "D9", "D8", "D7"]
# socket hole (1 = USB end of the main board) -> XIAO pin, wire colour, meaning
WIRES = [("5V", "#d62728", "電源"), ("GND", "#222222", "地"), ("D0", "#2ca02c", "影格脈衝"),
         ("D7", "#1f77b4", "RX（收主控）"), ("D3", "#ff7f0e", "TX（送主控）")]
BOARDS = [("A", "左攝影機", "C", ["", "", "33", "34", "35"]),
          ("B", "右攝影機", "K", ["", "", "39", "40", "41"])]
ROWS = "ABCDEFGHIJKLMNOPQRSTUVWX"

fig, ax = plt.subplots(figsize=(13, 8.4))
ax.set_xlim(0, 13)
ax.set_ylim(-0.8, 7.6)
ax.axis("off")

ax.text(6.5, 7.35, "XIAO 接主控板：每台 5 條（A、B 接法相同，只是插不同的排母）",
        ha="center", fontsize=16, weight="bold")

# XIAO, component side, USB up
x0, y0, w, h = 0.9, 1.3, 2.6, 4.9
ax.add_patch(FancyBboxPatch((x0, y0), w, h, boxstyle="round,pad=0.02,rounding_size=0.15",
                            fc="#e8eef5", ec="#333", lw=1.5))
ax.add_patch(Rectangle((x0 + w / 2 - 0.45, y0 + h - 0.05), 0.9, 0.35, fc="#bbb", ec="#333"))
ax.text(x0 + w / 2, y0 + h + 0.5, "USB-C\n（零件面朝上看，腳名以板子上印的為準）", ha="center", fontsize=10)
ax.text(x0 + w / 2, y0 + h / 2 + 0.3, "XIAO\nESP32S3", ha="center", va="center", fontsize=11,
        color="#555")
pin_y = [y0 + h - 0.55 - k * 0.62 for k in range(7)]
used = {p: c for p, c, _ in WIRES}
pos = {}
for k, (l, r) in enumerate(zip(LEFT, RIGHT)):
    for name, px, ha, tx in ((l, x0 + 0.22, "left", x0 + 0.45), (r, x0 + w - 0.22, "right", x0 + w - 0.45)):
        c = used.get(name)
        ax.plot(px, pin_y[k], "o", ms=11, mfc=c or "white", mec="#333", mew=1.2)
        ax.text(tx, pin_y[k], name, ha=ha, va="center", fontsize=11,
                weight="bold" if c else "normal", color="#000" if c else "#888")
        pos[name] = (px, pin_y[k])

# wires to a socket drawn once in the middle
sx = 7.0
sock_y = [5.6 - k * 0.75 for k in range(5)]
ax.add_patch(Rectangle((sx - 0.3, sock_y[-1] - 0.4), 0.6, sock_y[0] - sock_y[-1] + 0.8,
                       fc="#222", ec="#222"))
ax.text(sx, sock_y[0] + 0.65, "主控板上的\n5 孔排母", ha="center", fontsize=11)
for k, (pin, col, meaning) in enumerate(WIRES):
    px, py = pos[pin]
    start_x = px + (0.25 if pin in RIGHT else -0.25)
    if pin in LEFT:   # left-column pins go round the bottom of the board
        xs = [start_x, x0 - 0.35 - 0.1 * k, x0 - 0.35 - 0.1 * k, 4.4 + 0.12 * k, 4.4 + 0.12 * k, sx - 0.3]
        ys = [py, py, y0 - 0.9 - 0.12 * k, y0 - 0.9 - 0.12 * k, sock_y[k], sock_y[k]]
    else:
        xs = [start_x, 4.4 + 0.12 * k, 4.4 + 0.12 * k, sx - 0.3]
        ys = [py, py, sock_y[k], sock_y[k]]
    ax.plot(xs, ys, color=col, lw=2.6, solid_joinstyle="round")
    ax.plot(sx, sock_y[k], "s", ms=9, mfc="#666", mec="#999")
    ax.text(sx + 0.45, sock_y[k], f"第 {k + 1} 孔  {pin}", va="center", fontsize=12, weight="bold")
    ax.text(sx + 1.9, sock_y[k], meaning, va="center", fontsize=11, color="#444")
ax.text(sx + 0.45, sock_y[-1] - 0.55, "第 1 孔在靠主控 USB 的那一端", fontsize=10, color="#c00")

# table: where each board's socket is and the GPIOs
tx, ty = 6.6, 0.75
ax.text(tx, ty + 0.35, "排母位置（主控板編號 03）和對到的主控腳", fontsize=11, weight="bold")
for j, (tag, side, r0, gpios) in enumerate(BOARDS):
    i0 = ROWS.index(r0)
    rows = ROWS[i0:i0 + 5]
    g = "、".join(f"{p} → GPIO {gp}" if p != "D7" else f"D7 ← GPIO {gp}"
                 for (p, _, _), gp in zip(WIRES[2:], gpios[2:]))
    ax.text(tx, ty - 0.1 - j * 0.5, f"XIAO {tag}（{side}）：{rows[0]}～{rows[-1]} 排　{g}",
            fontsize=10.5)
ax.text(tx, ty - 1.15, "5V、GND 接反會燒 XIAO。插之前第 1 孔對 KF301 紅圈（5V）要嗶。",
        fontsize=10.5, color="#c00")

fig.savefig(OUT, dpi=150, bbox_inches="tight", facecolor="white")
print(OUT)
