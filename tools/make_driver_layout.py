"""Driver half board plan (TB6612 L and R are built the same): parts, rails and wiring.

The half board keeps rows X..M of the 5 x 7 cm board (the column numbers were on the cut-off
part), so columns are counted from the end with the original corner hole: c1..c18.
Seen from the component side as in the 11-18 photo: row X on the left, the cut edge (row M) on
the right, c1 at the top. Standoffs sit at the top-left corner and in the hole drilled near
the bottom-right. The TB6612 pins are in rows W and O (measured 11-18), c1..c8.

    uv run --no-project --with matplotlib python tools/make_driver_layout.py
"""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle

import make_plate_layout  # noqa: F401  (sets the CJK font)

OUT = Path(__file__).resolve().parent.parent / "mechanical" / "driver_layout.png"
ROWS = "XWVUTSRQPONM"            # left to right in the drawing
LEFT = ["PWMA", "AIN2", "AIN1", "STBY", "BIN1", "BIN2", "PWMB", "GND"]   # row W
RIGHT = ["VM", "VCC", "GND", "AO1", "AO2", "BO2", "BO1", "GND"]          # row O
GND_COL, VM_COL, V33_COL = 10, 12, 14
RAIL_ROWS = {"GND": ("W", "O"), "VM": ("W", "N"), "3V3": ("W", "O")}
C_PWR, C_GND, C_33, C_SIG, C_MOT = "#c0392b", "#333333", "#e67e22", "#2471a3", "#7d3c98"


def xy(row, col):
    return ROWS.index(row) + 1, col


def wire(ax, a, b, colour, lw=1.5, ls="--"):
    (x0, y0), (x1, y1) = xy(*a), xy(*b)
    ax.plot([x0, x1], [y0, y1], ls=ls, color=colour, lw=lw, zorder=4)


def rail(ax, col, rows, colour, label):
    wire(ax, (rows[0], col), (rows[1], col), colour, lw=3, ls="-")
    ax.text(13.3, col, label, ha="left", va="center", fontsize=7.5, color=colour)


def draw(ax):
    ax.add_patch(Rectangle((0.3, 0.2), 12.3, 19.3, fc="#c98b4f", ec="k", alpha=0.35))
    ax.plot([12.6, 12.6], [0.2, 19.5], color="k", lw=2, ls=(0, (2, 1)))
    ax.text(12.75, -0.4, "切開的邊", ha="left", va="center", fontsize=7)
    for (x, y) in [(0.4, 0.3), (12.1, 19.0)]:
        ax.add_patch(Rectangle((x - 1.1, y - 1.1), 2.2, 2.2, fc="#bbb", ec="none", alpha=0.6))
        ax.add_patch(Circle((x, y), 0.45, fc="w", ec="k"))
    ax.text(0.4, -0.7, "尼龍柱", ha="center", fontsize=7)
    ax.text(12.1, 20.1, "尼龍柱（新鑽的孔）", ha="center", fontsize=7)
    ax.plot(0.4, 19.0, "o", ms=7, mfc="w", mec="#999")
    for r in ROWS:
        for c in range(1, 19):
            ax.plot(*xy(r, c), ".", color="#8a5a2b", ms=2.5)
    for i, r in enumerate(ROWS):
        ax.text(i + 1, 0.0, r, ha="center", va="bottom", fontsize=7, color="#555")
    for c in range(1, 19):
        ax.text(-0.2, c, f"c{c}", ha="right", va="center", fontsize=6, color="#777")

    # TB6612 module
    ax.add_patch(Rectangle((1.5, 0.45), 9.0, 8.1, fc="#e74c3c", ec="k", alpha=0.25, zorder=1))
    ax.text(6, 4.6, "TB6612 模組，插在 8 孔排母上\n（排母在 W、O 排，c1～c8）", ha="center", va="center", fontsize=8)
    for i, (l, r) in enumerate(zip(LEFT, RIGHT)):
        c = i + 1
        for row, name, dx, ha in (("W", l, 0.35, "left"), ("O", r, -0.35, "right")):
            x, y = xy(row, c)
            ax.plot(x, y, "s", ms=6, mfc="k", mec="k", zorder=5)
            colour = (C_GND if name == "GND" else C_PWR if name == "VM" else
                      C_33 if name in ("VCC", "STBY", "PWMA", "PWMB") else
                      C_MOT if name.startswith(("AO", "BO")) else C_SIG)
            ax.text(x + dx, y, name, ha=ha, va="center", fontsize=6.5, color=colour, zorder=6)

    # rails on the copper side, rows W..N
    rail(ax, GND_COL, RAIL_ROWS["GND"], C_GND, "c10：GND 匯流（W～O）")
    rail(ax, VM_COL, RAIL_ROWS["VM"], C_PWR, "c12：VM 匯流（W～N，粗）")
    rail(ax, V33_COL, RAIL_ROWS["3V3"], C_33, "c14：3V3 匯流（W～O）")
    wire(ax, ("W", 8), ("W", GND_COL), C_GND, lw=2.2, ls="-")
    wire(ax, ("O", 8), ("O", GND_COL), C_GND, lw=2.2, ls="-")
    # VM pin to the VM rail: 18 AWG on the copper side
    ax.plot([xy("O", 1)[0], xy("N", 1)[0], xy("N", 1)[0]], [1, 1, VM_COL],
            color=C_PWR, lw=2.6, ls="--", zorder=4)
    ax.text(11.6, 6.5, "VM 腳 → VM 匯流\n18 AWG（銅箔面）", ha="center", va="center",
            fontsize=6.5, color=C_PWR, rotation=90)
    # 3V3: PWMA, STBY, PWMB along row X; VCC along row M
    wire(ax, ("W", 1), ("X", 2), C_33, lw=1.2)
    for c in (4, 7):
        wire(ax, ("W", c), ("X", c), C_33, lw=1.2)
    wire(ax, ("X", 2), ("X", V33_COL), C_33, lw=1.2)
    wire(ax, ("X", V33_COL), ("W", V33_COL), C_33, lw=1.2)
    ax.plot([xy("O", 2)[0], xy("M", 2)[0], xy("M", 2)[0], xy("O", 2)[0]], [2, 2, V33_COL, V33_COL],
            color=C_33, lw=1.2, ls="--", zorder=4)

    # bulk capacitors standing between the GND and VM rails
    for r in ("U", "P"):
        x, y = xy(r, 11)
        ax.add_patch(Circle((x, y), 1.7, fc="#1e8449", ec="k", alpha=0.35, zorder=3))
        ax.plot(*xy(r, VM_COL), "o", ms=5, mfc=C_PWR, mec="k", zorder=6)
        ax.plot(*xy(r, GND_COL), "o", ms=5, mfc="w", mec="k", zorder=6)
        ax.text(x, y, "330 µF\n長腳 c12", ha="center", va="center", fontsize=6, zorder=6)

    # encoder junctions: motor wire in c16, bundle wire in c17, bridged
    for r, name in (("W", "前 黃 A"), ("U", "前 綠 B"), ("S", "後 黃 A"), ("Q", "後 綠 B")):
        wire(ax, (r, 16), (r, 17), C_SIG, lw=2.4, ls="-")
        ax.text(xy(r, 16)[0], 18.0, name, ha="center", va="top", fontsize=6, color=C_SIG,
                rotation=90)
    ax.text(-0.9, 17.3, "編碼器訊號：c16 焊馬達的黃、綠線，\nc17 焊往主控的線，兩孔連起來", ha="right",
            va="center", fontsize=7, color=C_SIG)

    # wires in and out
    def arrow(x0, y0, x1, y1, text, colour, ha):
        ax.add_patch(FancyArrowPatch((x0, y0), (x1, y1), arrowstyle="-|>", mutation_scale=13,
                                     color=colour, lw=1.8))
        tx = x1 - 0.2 if ha == "right" else x0 + 0.2
        ax.text(tx, y1, text, ha=ha, va="center", fontsize=7.5, color=colour)
    arrow(0.3, 3.5, -2.6, 3.5, "AIN1、AIN2、BIN1、BIN2\n（W 排的腳）→ 主控 ", C_SIG, "right")
    arrow(0.3, 14.5, -2.6, 14.5, "編碼器 4 條（c17）、3V3、GND\n→ 主控 ", C_SIG, "right")
    arrow(16.8, 6.0, 12.8, 6.0, " 前馬達紅、白 → AO1、AO2\n 後馬達紅、白 → BO1、BO2", C_MOT, "left")
    arrow(16.8, 11.0, 12.8, 11.0, " 18 AWG：VM 紅、GND 黑\n （保護板那邊的 KF301）", C_PWR, "left")
    arrow(16.8, 15.0, 12.8, 15.0, " 兩顆馬達的藍 → c14 3V3\n 黑 → c10 GND", C_33, "left")

    ax.set_xlim(-9, 25); ax.set_ylim(21, -1.5)
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("驅動板（L、R 一樣），從零件面看，和 11-18 的照片同方向", fontsize=12)


def main():
    fig, ax = plt.subplots(figsize=(11, 8.6))
    draw(ax)
    fig.text(0.5, 0.02, "實線：鍍錫裸線或焊錫連起來；虛線：30 AWG 包皮線（銅箔面）。GND、3V3 匯流走 W～O 排，VM 匯流走 W～N 排；N 排給 VM 的粗線繞過，X、M 排給 3V3 的線繞過。"
             "\n裝上車時零件面朝地；W 排（邏輯）那邊朝車頭、主控板。紅腳的電容長腳（+）接 c12。灰色：尼龍柱附近不放東西。",
             ha="center", fontsize=8.5)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(OUT, dpi=150)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
