"""Base plate layout for review: what goes where on top of and under the 300 x 300 mm plate.

Sizes from mechanical/measurements.md (11-16). Origin at the plate centre, +y toward the
thrower (front), +x to the car's right as seen from behind. Both panels are seen from above;
the underside panel is see-through, not mirrored. Screw holes for the motor mounts, battery box
and perfboards are not drawn: mark them through the parts themselves.

Checks that no two parts on the same side overlap, then writes mechanical/plate_layout.png.

    uv run --no-project --with matplotlib python tools/make_plate_layout.py
"""

from itertools import combinations
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, Rectangle

OUT = Path(__file__).resolve().parent.parent / "mechanical" / "plate_layout.png"
FONT_FILE = "/Library/Fonts/Arial Unicode.ttf"
font_manager.fontManager.addfont(FONT_FILE)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT_FILE).get_name()

H = 150.0                    # half plate
BIN_BOTTOM, BIN_RIM = 115.0, 135.0
AXLE_Y = 110.0               # wheel centre 40 mm from the front/back edge
MOTOR = 70.0                 # gearbox face to the back of the encoder plug
PLUG = 20.0                  # room behind it for the encoder cable
MOUNT_T = 1.5                # motor mount sheet thickness
BRACKET = (28.0, 25.0)       # mount face on the plate: along x, along y
WHEEL_IN, WHEEL_W = 162.0, 37.0
CAM = (34.0, 25.0)           # camera seat footprint (camera_mount_template.pdf)
CAM_X = 130.0                # lens centres 260 mm apart; seats stay on the plate
BOLT_R = 100.0               # M4 bolts holding the bin

# (name, x0, y0, w, h, side, colour); side "top" or "under"
PARTS = []
for sx in (1, -1):
    for sy in (1, -1):
        x_out = sx * (H - MOUNT_T)
        x_in = sx * (H - MOUNT_T - MOTOR - PLUG)
        PARTS.append(("馬達", min(x_out, x_in), sy * AXLE_Y - 12.5, MOTOR + PLUG, 25,
                      "under", "#9aa7b8"))
for sx in (1, -1):
    PARTS.append(("攝影機座", sx * CAM_X - CAM[0] / 2, H - CAM[1], *CAM, "top", "#e8a33d"))
PARTS += [
    ("行動電源\n150×74×26", -75, -24, 150, 74, "under", "#cfe3c8"),
    ("電池盒\n80×63×20", -40, -94, 80, 63, "under", "#f2c6c6"),
    # turned 90 deg so the DevKitM-1 USB faces the left edge (11-18)
    ("洞洞板 1\n主控", -148, 20, 70, 50, "under", "#d9d2ef"),
    # the second 5x7 cm board cut in half, one TB6612 per side, halfway between its two motors
    # so the 18 cm motor cables reach (11-17)
    ("驅動板 L\nTB6612", -148, -30, 50, 35, "under", "#d9d2ef"),
    # turned 90 deg and moved forward, clear of the power bank USB plug (11-18 test fit)
    ("驅動板 R\nTB6612", 99, 45, 36, 50, "under", "#d9d2ef"),
    ("保護板、\n保險絲、\nKF301", 85, -90, 63, 50, "under", "#f5e6b8"),
    ("開關", 100, -146, 21, 15, "top", "#e88"),
]
# grams; power bank and battery box (with cells) weighed 11-16, the rest estimated;
# parts not listed are symmetric about the centre
MASS = {"行動電源": 400, "電池盒": 150, "洞洞板 1": 40, "驅動板 L": 25, "驅動板 R": 25, "保護板": 50, "開關": 5,
        "攝影機座": 15}
SYMMETRIC = 105 * 4 + 340 + 225 + 460 + 40   # motors, wheels and couplers, plate, bin, mounts
HOLES = [("XIAO 線孔", sx * 100, 135, 5) for sx in (1, -1)]
# zip tie holes, a pair on each side of the power bank
TIES = [(sx * 50, y) for sx in (1, -1) for y in (-28, 54)]
# at 45 deg, so the sides stay free for the TB6612 boards (11-17)
BOLTS = [(sx * BOLT_R / 2 ** 0.5, sy * BOLT_R / 2 ** 0.5) for sx in (1, -1) for sy in (1, -1)]


def overlap(a, b):
    return (a[1] < b[1] + b[3] and b[1] < a[1] + a[3] and a[2] < b[2] + b[4] and b[2] < a[2] + a[4])


def check():
    bad = [(a[0], b[0]) for a, b in combinations(PARTS, 2) if a[5] == b[5] and overlap(a, b)]
    for bx, by in BOLTS:              # washer about 12 mm across
        w = ("螺絲", bx - 6, by - 6, 12, 12)
        bad += [(p[0], "桶子螺絲") for p in PARTS if p[5] == "under" and overlap(p, w)]
    for p in PARTS:
        if not (-H <= p[1] and p[1] + p[3] <= H and -H <= p[2] and p[2] + p[4] <= H):
            bad.append((p[0], "底板外"))
    return bad


def centre_of_mass():
    m = mx = my = 0.0
    for name, x0, y0, w, h, *_ in PARTS:
        g = next((v for k, v in MASS.items() if name.startswith(k)), 0)
        m += g; mx += g * (x0 + w / 2); my += g * (y0 + h / 2)
    total = m + SYMMETRIC
    return total, mx / total, my / total


def panel(ax, side, title):
    ax.add_patch(Rectangle((-H, -H), 2 * H, 2 * H, fc="#f6efe2", ec="k", lw=1.5))
    for sx in (1, -1):
        for sy in (1, -1):
            x0 = sx * WHEEL_IN if sx > 0 else -WHEEL_IN - WHEEL_W
            ax.add_patch(Rectangle((x0, sy * AXLE_Y - 40), WHEEL_W, 80, fc="#444", ec="k",
                                   alpha=0.35 if side == "top" else 0.8))
    if side == "top":
        ax.add_patch(Circle((0, 0), BIN_BOTTOM, fc="#cde0f5", ec="#2b6cb0", lw=1.2))
        ax.add_patch(Circle((0, 0), BIN_RIM, fc="none", ec="#2b6cb0", ls="--"))
        ax.text(0, 0, "桶底 Ø230\n（虛線：桶口 Ø270）", ha="center", va="center", fontsize=9)
    for bx, by in BOLTS:
        ax.add_patch(Circle((bx, by), 2.2, fc="k"))
    for x, y in TIES:
        ax.add_patch(Circle((x, y), 2.5, fc="w", ec="k"))
    for name, x, y, r in HOLES:
        ax.add_patch(Circle((x, y), r, fc="w", ec="k"))
        ax.text(x, y + 8, name, ha="center", va="bottom", fontsize=7)
    for name, x0, y0, w, h, s, c in PARTS:
        if s != side:
            continue
        ax.add_patch(Rectangle((x0, y0), w, h, fc=c, ec="k"))
        ax.text(x0 + w / 2, y0 + h / 2, name, ha="center", va="center", fontsize=7.5)
    ax.annotate("", (0, H + 28), (0, H + 6), arrowprops=dict(arrowstyle="->"))
    ax.text(0, H + 31, "丟的人（前）", ha="center", va="bottom", fontsize=9)
    ax.set_xlim(-210, 210); ax.set_ylim(-175, 205)
    ax.set_aspect("equal"); ax.set_title(title, fontsize=12)
    ax.set_xticks(range(-150, 151, 50)); ax.set_yticks(range(-150, 151, 50))
    ax.grid(alpha=0.3); ax.tick_params(labelsize=7)


def main():
    bad = check()
    if bad:
        raise SystemExit(f"overlap: {bad}")
    total, cx, cy = centre_of_mass()
    print(f"total {total:.0f} g, centre of mass ({cx:+.1f}, {cy:+.1f}) mm")
    fig, axes = plt.subplots(1, 2, figsize=(14, 7.2))
    for ax in axes:
        ax.plot(cx, cy, marker="+", ms=14, mew=2, color="r")
    panel(axes[0], "top", "底板上面")
    panel(axes[1], "under", "底板下面（從上面透視）")
    fig.text(0.5, 0.01, "單位 mm，原點在底板中心。黑點：桶子 M4 螺絲（離中心 100 mm、45° 方向）。"
             "灰色：輪子（在底板外側）。馬達含後面 20 mm 插線空間。白色小圓：行動電源的束帶孔 Ø5。"
             f"紅色十字：重心（估 {total:.0f} g，偏 {cx:+.1f}, {cy:+.1f} mm）", ha="center", fontsize=9)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(OUT, dpi=150)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
