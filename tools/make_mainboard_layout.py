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
J1_COL, J3_COL = 16, 7
TO_L = {"4", "5", "15", "16", "8", "9", "12", "13"}
TO_R = {"6", "7", "17", "18", "10", "11", "14"}       # plus 21 on J3
XIAO = {"A": (3, "C", ["5V", "GND", "D6 TX→33", "D7 RX←34", "D0→37"]),
        "B": (3, "M", ["5V", "GND", "D6 TX→35", "D7 RX←36", "D0→38"])}
C_L, C_R, C_X, C_PWR, C_GND = "#c0392b", "#2471a3", "#7d3c98", "#e67e22", "#333333"


def xy(col, row):
    """Hole position in the drawing: column 18 on the left, row A at the bottom."""
    return 19 - col, ROWS.index(row) + 1


def wire(ax, a, b, colour, lw=1.6, ls="--"):
    (x0, y0), (x1, y1) = xy(*a), xy(*b)
    ax.plot([x0, x1], [y0, y1], ls=ls, color=colour, lw=lw, zorder=4)


def board(ax):
    ax.add_patch(Rectangle((-0.3, -0.8), 19.6, 26.6, fc="#c98b4f", ec="k", alpha=0.35))
    for x, y in [(-0.1, -0.5), (19.1, -0.5), (-0.1, 25.5), (19.1, 25.5)]:
        ax.plot(x, y, "o", ms=9, mfc="w", mec="k")
    for c in range(1, 19):
        for r in ROWS:
            ax.plot(*xy(c, r), ".", color="#8a5a2b", ms=2.5)
    for c in range(1, 19):
        ax.text(19 - c, -0.15, f"{c:02d}", ha="center", va="top", fontsize=6.5, color="#555")
    for i, r in enumerate(ROWS):
        ax.text(19.9, i + 1, r, ha="center", va="center", fontsize=6.5, color="#555")

    # DevKitM-1 outline, USB end at the bottom (row A), module end past row V
    ax.add_patch(Rectangle((2.5, -0.9), 10, 26.2, fc="#222", ec="k", alpha=0.12, zorder=1))
    ax.text(7.5, 12.5, "DevKitM-1\n（正面朝外插在排母上）\n板子下面只走銅箔面的線",
            ha="center", va="center", fontsize=8, color="#444")
    ax.text(7.5, -1.6, "USB 端（朝車子左側外緣）", ha="center", va="top", fontsize=8.5,
            fontweight="bold")
    for i, name in enumerate(J1):
        x, y = xy(J1_COL, ROWS[i])
        c = C_L if name in TO_L else C_R if name in TO_R else C_GND
        ax.plot(x, y, "s", ms=5.5, mfc="k", mec="k", zorder=5)
        ax.text(x + 0.45, y, name, ha="left", va="center", fontsize=6.5, color=c, zorder=6,
                fontweight="bold" if c != C_GND else "normal")
    for i, name in enumerate(J3):
        x, y = xy(J3_COL, ROWS[i])
        c = C_R if name == "21" else C_X if name in {"33", "34", "35", "36", "37", "38"} else C_GND
        ax.plot(x, y, "s", ms=5.5, mfc="k", mec="k", zorder=5)
        ax.text(x - 0.45, y, name, ha="right", va="center", fontsize=6.5, color=c, zorder=6,
                fontweight="bold" if c != C_GND else "normal")

    # XIAO connectors: 5-hole female headers cut from the leftover strip
    for tag, (col, r0, pins) in XIAO.items():
        i0 = ROWS.index(r0)
        x, y = xy(col, r0)
        ax.add_patch(Rectangle((x - 0.45, y - 0.45), 0.9, 4.9, fc="#111", ec="k", zorder=3))
        ax.text(24.6, y + 2, f"XIAO {tag}\n5 孔排母\n（編號 03）", ha="left", va="center",
                fontsize=7.5, color=C_X)
        for k, p in enumerate(pins):
            ax.text(20.6, y + k, p, ha="left", va="center", fontsize=6, color=C_X)
        for k, gpio in ((2, "33" if tag == "A" else "35"), (3, "34" if tag == "A" else "36"),
                        (4, "37" if tag == "A" else "38")):
            wire(ax, (col, ROWS[i0 + k]), (J3_COL, ROWS[J3.index(gpio)]), C_X)

    # 5 V terminal from the power bank, pins two holes apart
    ax.add_patch(Rectangle((16.4, 19.5), 2.4, 3.0, fc="#2e86c1", ec="k", alpha=0.7, zorder=3))
    ax.text(20.6, 21, "KF301 行動電源（編號 02）\nT 排 = 5V、V 排 = GND", ha="left", va="center",
            fontsize=7, color=C_PWR)
    wire(ax, (2, "T"), (3, "C"), C_PWR)
    wire(ax, (2, "T"), (3, "M"), C_PWR)
    wire(ax, (2, "T"), (J1_COL, "B"), C_PWR)

    # GND bus along row X on the copper side
    wire(ax, (1, "X"), (18, "X"), C_GND, lw=2.6, ls="-")
    ax.text(9.5, 24.45, "GND 匯流（銅箔面，鍍錫線沿 X 排）", ha="center", va="bottom", fontsize=7)
    wire(ax, (J3_COL, "V"), (J3_COL, "X"), C_GND)
    wire(ax, (2, "V"), (2, "X"), C_GND)
    wire(ax, (3, "D"), (1, "D"), C_GND)
    wire(ax, (1, "D"), (1, "X"), C_GND)
    wire(ax, (3, "N"), (1, "N"), C_GND)

    # battery divider next to GPIO 1
    x, y = xy(18, "P")
    ax.add_patch(Rectangle((x - 0.25, y + 0.6), 0.5, 2.8, fc="#f5cba7", ec="k", zorder=3))
    ax.text(x - 0.4, y + 2, "100k", ha="right", va="center", fontsize=6.5, rotation=90)
    x, y = xy(17, "T")
    ax.add_patch(Rectangle((x - 0.25, y + 0.6), 0.5, 2.8, fc="#f5cba7", ec="k", zorder=3))
    ax.text(x + 0.35, y + 2.4, "20k", ha="left", va="center", fontsize=6.5, rotation=90)
    x, y = xy(18, "U")
    ax.add_patch(Rectangle((x - 0.3, y + 0.7), 0.6, 1.6, fc="#f7dc6f", ec="k", zorder=3))
    ax.text(x - 0.4, y + 1.5, "104", ha="right", va="center", fontsize=6.5, rotation=90)
    wire(ax, (18, "T"), (J1_COL, "T"), "#a04000", lw=2.2, ls="-")
    wire(ax, (18, "T"), (18, "U"), "#a04000", lw=2.2, ls="-")
    ax.text(0.2, 15.3, "← VM 細線\n（KF301，開關後）", ha="left", va="top", fontsize=6.5)

    # bundles leaving the back edge (column 18 side)
    ax.add_patch(FancyArrowPatch((0.6, 8), (-2.4, 8), arrowstyle="-|>", mutation_scale=14,
                                 color=C_L, lw=2))
    ax.text(-2.6, 8, "到驅動板 L（後方）\n4 5 15 16 ／ 8 9 12 13\n＋3V3、GND\n10 條", ha="right",
            va="center", fontsize=7.5, color=C_L)
    ax.add_patch(FancyArrowPatch((0.6, 4), (-2.4, 4), arrowstyle="-|>", mutation_scale=14,
                                 color=C_R, lw=2))
    ax.text(-2.6, 4, "到驅動板 R（右後方）\n6 7 17 18 ／ 10 11 14 21\n＋3V3、GND\n10 條，25～30 cm",
            ha="right", va="center", fontsize=7.5, color=C_R)
    ax.add_patch(FancyArrowPatch((0.6, 23.5), (-2.4, 23.5), arrowstyle="-|>", mutation_scale=14,
                                 color=C_GND, lw=2))
    ax.text(-2.6, 23.5, "共地線到 KF301 GND\n（只接這一條）", ha="right", va="center", fontsize=7.5)
    ax.add_patch(FancyArrowPatch((20.6, 10), (23.0, 10), arrowstyle="-|>", mutation_scale=14,
                                 color=C_X, lw=2))
    ax.text(23.2, 10, "XIAO A、B 的杜邦線\n（往前，從底板前面的線孔下來）", ha="left", va="center",
            fontsize=7.5, color=C_X)
    ax.text(-0.3, 26.8, "← 車子後方（驅動板）", ha="left", va="bottom", fontsize=8.5)
    ax.text(19.6, 26.8, "車子前方（丟的人）→", ha="right", va="bottom", fontsize=8.5)

    ax.set_xlim(-11, 33); ax.set_ylim(-3, 28)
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
    ax.annotate("", (98, 0), (-90, 15), arrowprops=dict(arrowstyle="->", color=C_R, lw=2,
                                                       connectionstyle="arc3,rad=0.15"))
    ax.annotate("", (-100, 130), (-110, 70), arrowprops=dict(arrowstyle="<-", color=C_X, lw=2))
    ax.annotate("", (100, 130), (-90, 70), arrowprops=dict(arrowstyle="<-", color=C_X, lw=1.5,
                                                          ls="--", connectionstyle="arc3,rad=-0.2"))


def main():
    fig, axes = plt.subplots(1, 2, figsize=(17, 8.6), gridspec_kw={"width_ratios": [1, 1.25]})
    placement(axes[0])
    board(axes[1])
    fig.text(0.5, 0.012, "實線：零件面的零件；虛線：銅箔面的線（裝上車後朝底板）。紅：到驅動板 L；"
             "藍：到驅動板 R；紫：XIAO；橘：5V；黑：GND。排母在編號 16、07是照 11-18 的照片估的，插上去數孔確認。",
             ha="center", fontsize=9)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(OUT, dpi=150)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
