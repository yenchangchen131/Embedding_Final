"""Driver half board plan (TB6612 L and R are built the same): parts and wiring.

The half board keeps rows X..M of the 5 x 7 cm board (the column numbers were on the cut-off
part), so columns are counted from the end with the original corner hole: c1..c18.
Seen from the component side as in the 11-18 photo: row X on the left, the cut edge (row M) on
the right, c1 at the top. Standoffs sit at the top-left corner and in the hole drilled near
the bottom-right. The TB6612 plugs into two 8-hole female headers in rows W and O, c1..c8.

Kept short on purpose (11-18): no rails. Both 330 uF sit right at the VM and GND pins, lying
down past the board edge; 3V3 is one L-shaped bare wire; power, motor and bundle wires solder
straight onto the header pins; the encoder signals are spliced off the board.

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
C_PWR, C_GND, C_33, C_SIG, C_MOT = "#c0392b", "#333333", "#e67e22", "#2471a3", "#7d3c98"


def xy(row, col):
    return ROWS.index(row) + 1, col


def line(ax, a, b, colour, lw=2.6, ls="-"):
    (x0, y0), (x1, y1) = xy(*a), xy(*b)
    ax.plot([x0, x1], [y0, y1], ls=ls, color=colour, lw=lw, zorder=4)


def arrow(ax, x0, y0, x1, y1, text, colour):
    ax.add_patch(FancyArrowPatch((x0, y0), (x1, y1), arrowstyle="-|>", mutation_scale=13,
                                 color=colour, lw=1.8))
    out = x1 if abs(x1 - 6) > abs(x0 - 6) else x0      # the end away from the board
    left = out < 6
    ax.text(out - 0.2 if left else out + 0.2, y1, text, ha="right" if left else "left",
            va="center", fontsize=7.5, color=colour)


def draw(ax):
    ax.add_patch(Rectangle((0.3, 0.2), 12.3, 19.3, fc="#c98b4f", ec="k", alpha=0.35))
    ax.plot([12.6, 12.6], [0.2, 19.5], color="k", lw=2, ls=(0, (2, 1)))
    ax.text(12.75, 19.9, "切開的邊", ha="left", va="center", fontsize=7)
    for (x, y) in [(0.4, 0.3), (12.1, 19.0)]:
        ax.add_patch(Rectangle((x - 1.1, y - 1.1), 2.2, 2.2, fc="#bbb", ec="none", alpha=0.6))
        ax.add_patch(Circle((x, y), 0.45, fc="w", ec="k"))
    ax.text(-0.9, 0.3, "尼龍柱", ha="right", va="center", fontsize=7)
    ax.text(12.1, 20.6, "尼龍柱（新鑽的孔）", ha="center", fontsize=7)
    for r in ROWS:
        for c in range(1, 19):
            ax.plot(*xy(r, c), ".", color="#8a5a2b", ms=2.5)
    for i, r in enumerate(ROWS):
        ax.text(i + 1, 19.9, r, ha="center", va="center", fontsize=7, color="#555")
    for c in range(1, 19):
        ax.text(-0.2, c, f"c{c}", ha="right", va="center", fontsize=6, color="#777")

    # TB6612 in two 8-hole female headers
    ax.add_patch(Rectangle((1.5, 0.45), 9.0, 8.1, fc="#e74c3c", ec="k", alpha=0.18, zorder=1))
    ax.text(6, 13.2, "TB6612 插在兩條 8 孔排母上（W、O 排，c1～c8）\n下面的孔先走完 3V3 的線再插模組",
            ha="center", va="center", fontsize=7.5)
    for i, (l, r) in enumerate(zip(LEFT, RIGHT)):
        c = i + 1
        for row, name, dx, ha in (("W", l, 0.35, "left"), ("O", r, -0.35, "right")):
            x, y = xy(row, c)
            ax.plot(x, y, "s", ms=6, mfc="k", mec="k", zorder=5)
            colour = (C_GND if name == "GND" else C_PWR if name == "VM" else
                      C_33 if name in ("VCC", "STBY", "PWMA", "PWMB") else
                      C_MOT if name.startswith(("AO", "BO")) else C_SIG)
            ax.text(x + dx, y, name, ha=ha, va="center", fontsize=6.5, color=colour, zorder=6)

    # 3V3: bare wire down row V (c1..c7) bridged to PWMA, STBY, PWMB, then along c2 to VCC
    line(ax, ("V", 1), ("V", 7), C_33)
    line(ax, ("V", 2), ("O", 2), C_33)
    for c in (1, 4, 7):
        line(ax, ("W", c), ("V", c), C_33, lw=4)
    ax.text(3.35, 9.3, "3V3：鍍錫裸線\nV 排 c1～c7，\n再沿 c2 接到 VCC", ha="left", va="top",
            fontsize=7, color=C_33)

    # both 330 uF on VM and GND: legs in N c1 (+) and N c3 (-), lying down past the edges
    for row in ("N",):
        for c, fc in ((1, C_PWR), (3, "w")):
            ax.plot(*xy(row, c), "o", ms=6, mfc=fc, mec="k", zorder=6)
    line(ax, ("N", 1), ("O", 1), C_PWR, lw=4)
    line(ax, ("N", 3), ("O", 3), C_GND, lw=4)
    ax.add_patch(Rectangle((12.9, 0.25), 4.6, 3.5, fc="#1e8449", ec="k", alpha=0.35, zorder=3))
    ax.text(15.2, 2.0, "330 µF ①\n躺平，伸出切開的邊", ha="center", va="center", fontsize=6.5)
    ax.add_patch(Rectangle((9.25, -5.0), 3.5, 4.6, fc="#1e8449", ec="k", alpha=0.35, zorder=3))
    ax.text(11.0, -2.7, "330 µF ②\n躺平，伸出\nc1 那邊", ha="center", va="center", fontsize=6.5)
    ax.text(13.2, -2.7, "兩顆的腳插同一對孔：\nN,c1（長腳 +）、N,c3（−），\n腳彎過去和 VM、GND 腳焊在一起",
            ha="left", va="center", fontsize=7, color=C_PWR)

    # wires that solder straight onto the pins
    arrow(ax, 0.3, 3.5, -2.6, 3.5, "AIN2 c2、AIN1 c3、BIN1 c5、BIN2 c6\n直接焊在 W 排的腳 → 主控", C_SIG)
    arrow(ax, 0.3, 8.0, -2.6, 8.0, "GND：主控來的 GND、兩顆馬達的黑\n從 X 排 c8、c9 穿過來焊在 GND 腳（W,c8）", C_GND)
    arrow(ax, 0.3, 12.5, -2.6, 12.5, "3V3：主控來的 3V3、兩顆馬達的藍\n從 U 排 c5、c6 穿過來焊在 V 排的裸線", C_33)
    arrow(ax, 20.5, 6.0, 12.8, 6.0, "前馬達紅、白 → AO1 c4、AO2 c5\n後馬達紅、白 → BO2 c6、BO1 c7\n從 N 排 c4～c7 穿過來", C_MOT)
    arrow(ax, 20.5, 9.5, 12.8, 9.5, "18 AWG 紅 → VM 腳（O,c1）\n18 AWG 黑 → GND 腳（O,c3）\n直接焊在腳上，束帶固定", C_PWR)
    ax.text(6, 16.0, "編碼器的黃、綠不上板：在板子外面和往主控的線\n直接接起來（扭好、焊、套熱縮管）",
            ha="center", va="center", fontsize=7.5, color=C_SIG)

    ax.set_xlim(-11, 31); ax.set_ylim(21.2, -5.8)
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("驅動板（L、R 一樣），從零件面看，和 11-18 的照片同方向", fontsize=12)


def main():
    fig, ax = plt.subplots(figsize=(11.5, 8.6))
    draw(ax)
    fig.text(0.5, 0.02, "粗實線：焊錫或零件的腳連起來；細實線：鍍錫裸線（銅箔面）。"
             "N,c3（GND）緊鄰 N,c4（AO1），V 排的 3V3 線緊鄰 W 排的 AIN、BIN 腳，焊錫不能連過去。\n"
             "裝上車時零件面朝地、W 排朝車頭，兩塊同方向；驅動板 L 的電容②會伸出底板左緣約 1 cm，R 的伸向行動電源那側。",
             ha="center", fontsize=8.5)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(OUT, dpi=150)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
