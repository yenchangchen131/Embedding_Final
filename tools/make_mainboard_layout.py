"""Main perfboard plan for review: where the DevKitM-1, connectors and divider go, and the wiring.

Left: the underside of the base plate (see-through from above, like plate_layout.png) with the
main board turned so its USB end faces the car's left edge, and where each bundle leaves.
Right: the 5 x 7 cm perfboard seen from the component side (the side the DevKitM-1 plugs into),
USB end at the bottom, with the hole labels printed on the board (columns 01-18, rows A-X).
Header columns 16 and 07 are read off the 11-18 mock-up photo; check by plugging in.

Under the plate the component side faces the floor and the copper side faces the plate, so
the wires drawn dashed run on the copper side in the 10 mm gap.

    uv run --no-project --with matplotlib python tools/make_mainboard_layout.py
"""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, Rectangle

import make_plate_layout as plate

OUT = Path(__file__).resolve().parent.parent / "mechanical" / "mainboard_layout.png"
ROWS = "ABCDEFGHIJKLMNOPQRSTUVWX"
J1 = ["G", "5V", "18", "17", "16", "15", "14", "13", "12", "11", "10", "9", "8", "7", "6", "5",
      "4", "3", "2", "1", "0", "3V3"]
J3 = ["47", "48", "19", "20", "21", "26", "33", "34", "35", "36", "37", "38", "39", "40", "41",
      "42", "TX", "RX", "45", "46", "RST", "G"]
J1_COL, J3_COL = 15, 6          # 11-18: measured 16 and 07, then moved one hole toward 01
TO_L = {"4", "5", "15", "16", "8", "9", "12", "13"}
TO_R = {"6", "7", "17", "18", "10", "11", "14"}       # plus 21 on J3
# 5-hole headers in column 03, same pin order bottom to top; (pin, J3 GPIO it goes to)
XIAO = {"A": (3, "C", [("5V", None), ("GND", None), ("D0", "33"), ("D7 RX", "34"), ("TX(D3)", "35")]),
        "B": (3, "K", [("5V", None), ("GND", None), ("D0", "39"), ("D7 RX", "40"), ("TX(D3)", "41")])}
BUS = "W"                       # GND bus row; row X and the corner holes are kept for the standoffs
BUS_COLS = (3, 17)
C_L, C_R, C_X, C_PWR, C_GND = "#c0392b", "#2471a3", "#7d3c98", "#e67e22", "#333333"


def xy(col, row):
    """Hole position in the drawing: column 18 on the left, row A at the bottom."""
    return 19 - col, ROWS.index(row) + 1


def wire(ax, a, b, colour, lw=1.6, ls="--"):
    (x0, y0), (x1, y1) = xy(*a), xy(*b)
    ax.plot([x0, x1], [y0, y1], ls=ls, color=colour, lw=lw, zorder=4)


def part(ax, a, b, label, fc, side="left"):
    """A resistor or capacitor lying between holes a and b in the same column."""
    (x, y0), (_, y1) = xy(*a), xy(*b)
    lo, hi = min(y0, y1), max(y0, y1)
    ax.plot([x, x], [lo, hi], color="#777", lw=1, zorder=3)
    ax.add_patch(Rectangle((x - 0.28, lo + 0.45), 0.56, hi - lo - 0.9, fc=fc, ec="k", zorder=4))
    dx = -0.45 if side == "left" else 0.45
    ax.text(x + dx, (lo + hi) / 2, label, ha="right" if side == "left" else "left", va="center",
            fontsize=7, rotation=90)


def arrow(ax, y, text, colour, right=False):
    x0, x1 = (19.6, 22.0) if right else (0.4, -2.0)
    ax.add_patch(FancyArrowPatch((x0, y), (x1, y), arrowstyle="-|>", mutation_scale=14,
                                 color=colour, lw=2))
    ax.text(x1 + (0.2 if right else -0.2), y, text, ha="left" if right else "right", va="center",
            fontsize=7.5, color=colour)


def board(ax):
    ax.add_patch(Rectangle((-0.3, -0.8), 19.6, 26.6, fc="#c98b4f", ec="k", alpha=0.35))
    for x, y in [(-0.1, -0.5), (19.1, -0.5), (-0.1, 25.5), (19.1, 25.5)]:
        ax.plot(x, y, "o", ms=9, mfc="w", mec="k")
        ax.add_patch(Rectangle((x - 1.6, y - 1.6), 3.2, 3.2, fc="#bbb", ec="none", alpha=0.5))
    for c in range(1, 19):
        for r in ROWS:
            ax.plot(*xy(c, r), ".", color="#8a5a2b", ms=2.5)
    for c in range(1, 19):
        ax.text(19 - c, -0.15, f"{c:02d}", ha="center", va="top", fontsize=6.5, color="#555")
    for i, r in enumerate(ROWS):
        ax.text(19.9, i + 1, r, ha="center", va="center", fontsize=6.5, color="#555")

    # DevKitM-1 outline, USB end at the bottom (row A), module end past row V
    x15, x06 = 19 - J1_COL, 19 - J3_COL
    ax.add_patch(Rectangle((x15 - 0.5, -0.9), x06 - x15 + 1, 26.2, fc="#222", ec="k", alpha=0.12,
                           zorder=1))
    ax.text((x15 + x06) / 2, 13, "DevKitM-1\n（正面朝外）\n\n下面只走\n銅箔面的線",
            ha="center", va="center", fontsize=8, color="#444")
    ax.text((x15 + x06) / 2, -1.6, "USB 端（朝車子左側外緣）", ha="center", va="top", fontsize=8.5)
    for i, name in enumerate(J1):
        x, y = xy(J1_COL, ROWS[i])
        c = C_L if name in TO_L else C_R if name in TO_R else C_GND
        ax.plot(x, y, "s", ms=5.5, mfc="k", mec="k", zorder=5)
        ax.text(x + 0.45, y, name, ha="left", va="center", fontsize=6.5, color=c, zorder=6)
    for i, name in enumerate(J3):
        x, y = xy(J3_COL, ROWS[i])
        c = C_R if name == "21" else C_X if name in {"33", "34", "35", "39", "40", "41"} else C_GND
        ax.plot(x, y, "s", ms=5.5, mfc="k", mec="k", zorder=5)
        ax.text(x - 0.45, y, name, ha="right", va="center", fontsize=6.5, color=c, zorder=6)

    # GND bus: tinned wire on the copper side along row W
    wire(ax, (BUS_COLS[0], BUS), (BUS_COLS[1], BUS), C_GND, lw=2.8, ls="-")
    ax.text(10, ROWS.index(BUS) + 1.45, "GND 匯流：W 排 03～17，鍍錫裸線（銅箔面）", ha="center",
            va="bottom", fontsize=7)
    wire(ax, (J3_COL, "V"), (J3_COL, BUS), C_GND, lw=2.2, ls="-")

    # XIAO connectors
    for tag, (col, r0, pins) in XIAO.items():
        i0 = ROWS.index(r0)
        x, y = xy(col, r0)
        ax.add_patch(Rectangle((x - 0.45, y - 0.45), 0.9, 4.9, fc="#111", ec="k", zorder=3))
        ax.text(23.6, y + 2, f"XIAO {tag}\n5 孔排母\n編號 03\n{r0}～{ROWS[i0 + 4]} 排", ha="left",
                va="center", fontsize=7.5, color=C_X)
        for k, (pin, gpio) in enumerate(pins):
            ax.text(20.6, y + k, pin + (f" → {gpio}" if gpio else ""), ha="left", va="center",
                    fontsize=6.5, color=C_X if gpio else C_PWR if pin == "5V" else C_GND)
            if gpio:
                wire(ax, (col, ROWS[i0 + k]), (J3_COL, ROWS[J3.index(gpio)]), C_X)
        wire(ax, (col, ROWS[i0 + 1]), (4, BUS), C_GND, lw=1.2)

    # 5 V terminal lying along row S, screw openings toward row X (the power bank side)
    ax.add_patch(Rectangle((xy(3, "S")[0] - 0.5, 18.6), 2.9, 2.6, fc="#2e86c1", ec="k", alpha=0.7,
                           zorder=3))
    for c in (3, 1):
        ax.plot(*xy(c, "S"), "o", ms=4, mfc="w", mec="k", zorder=5)
    ax.text(20.6, 19, "KF301（行動電源）\nS 排：03 = 5V、01 = GND\n開口朝 X 排", ha="left",
            va="center", fontsize=7, color=C_PWR)
    wire(ax, (1, "S"), (3, BUS), C_GND, lw=1.2)
    wire(ax, (3, "S"), (3, "K"), C_PWR, lw=2.4)
    wire(ax, (3, "K"), (3, "C"), C_PWR, lw=2.4)
    wire(ax, (3, "S"), (J1_COL, "B"), C_PWR, lw=2.4)

    # battery divider next to GPIO 1, kept off the corner by the column-18 standoff
    wire(ax, (J1_COL, "T"), (18, "T"), "#a04000", lw=2.6, ls="-")
    part(ax, (18, "T"), (18, "P"), "100k", "#f5cba7")
    part(ax, (17, "T"), (17, BUS), "20k", "#f5cba7", side="right")
    part(ax, (16, "T"), (16, "V"), "104", "#f7dc6f", side="right")
    wire(ax, (16, "V"), (16, BUS), C_GND, lw=2.2, ls="-")
    arrow(ax, ROWS.index("P") + 1, "VM 細線（KF301，開關後）\n焊在 100k 下端", "#a04000")

    # bundles leaving the back edge
    arrow(ax, 10.2, "到驅動板 L（後方）\n4 5 15 16 ／ 12 13\n3V3、GND，8 條", C_L)
    # FL is next to the main board, so its encoder cable reaches the pins without a bundle (11-19)
    arrow(ax, 13.3, "左前馬達排線的黃 → 8、綠 → 9\n直接焊，不經杜邦線（排線從 X 排那側過來）", C_L)
    arrow(ax, 5, "到驅動板 R（右前方）\n6 7 17 18 ／ 10 11 14 ＋ 21\n3V3、GND，10 條，25～30 cm", C_R)
    arrow(ax, ROWS.index(BUS) + 1, "共地線到 KF301 GND：不接\n（線束的黑線已經共地）", C_GND)
    arrow(ax, 9.5, "XIAO A、B 的杜邦線\n（往前，從底板前面的線孔下來）", C_X, right=True)
    ax.text(-0.3, 26.8, "← 車子後方（驅動板）", ha="left", va="bottom", fontsize=8.5)
    ax.text(19.6, 26.8, "車子前方（丟的人）→", ha="right", va="bottom", fontsize=8.5)

    ax.set_xlim(-11, 28); ax.set_ylim(-3, 28)
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("主控板（洞洞板 1），從零件面看，USB 端在下", fontsize=12)


def placement(ax):
    plate.PARTS = [p for p in plate.PARTS if not p[0].startswith("洞洞板 1")]
    plate.PARTS.append(("洞洞板 1\n主控", -148, 20, 70, 50, "under", "#d9d2ef"))
    bad = plate.check()
    if bad:
        raise SystemExit(f"overlap: {bad}")
    plate.panel(ax, "under", "底板下面（從上面透視）：主控板轉 90°")
    ax.annotate("USB", (-150, 45), (-195, 45), fontsize=9, ha="center", va="center",
                arrowprops=dict(arrowstyle="->", lw=1.5))
    ax.annotate("", (-125, 5), (-125, 20), arrowprops=dict(arrowstyle="->", color=C_L, lw=2))
    ax.annotate("", (97, 60), (-78, 40), arrowprops=dict(arrowstyle="->", color=C_R, lw=2,
                                                       connectionstyle="arc3,rad=0.15"))
    ax.annotate("", (-100, 130), (-110, 70), arrowprops=dict(arrowstyle="<-", color=C_X, lw=2))
    ax.annotate("", (100, 130), (-90, 70), arrowprops=dict(arrowstyle="<-", color=C_X, lw=1.5,
                                                          ls="--", connectionstyle="arc3,rad=-0.2"))


def main():
    fig, axes = plt.subplots(1, 2, figsize=(17, 8.6), gridspec_kw={"width_ratios": [1, 1.25]})
    placement(axes[0])
    board(axes[1])
    fig.text(0.5, 0.012, "實線：零件面的零件；虛線：銅箔面的線（裝上車後朝底板）。紅：到驅動板 L；"
             "藍：到驅動板 R；紫：XIAO；橘：5V（用兩條 30 AWG 並在一起）；黑：GND。灰色方塊：尼龍柱和螺帽，附近的孔不用。",
             ha="center", fontsize=9)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(OUT, dpi=150)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
