"""Overall wiring under the plate: where each cable runs and how long to cut it.

Same view as the underside panel of plate_layout.png (seen from above, see-through). The
paths are drawn on the parts' positions from make_plate_layout.py; lengths are the path
length plus room at each end to reach the pin, rounded up to 1 cm. Measure on the car
before cutting: the paths are a plan, not a measurement.

    uv run --no-project --with matplotlib python tools/make_routing_layout.py
"""

from math import ceil, hypot
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import make_plate_layout as plate

OUT = Path(__file__).resolve().parent.parent / "mechanical" / "routing_layout.png"
P = 2.54


def main_pin(col, row):
    """Main board hole (column 01..18, row A..X) on the plate: USB end (row A) at the left edge."""
    return -143.2 + "ABCDEFGHIJKLMNOPQRSTUVWX".index(row) * P, 22.5 + (18 - col) * P


# (label, colour, line style, points, extra mm for the ends, note)
J15 = main_pin(15, "J")
CABLES = [
    ("杜邦線束 L（8 條）", "#c0392b", "-",
     [main_pin(15, "J"), (-121, 12), (-121, 2)], 60, "灰白再多留 5 cm；FL 的黃綠直接焊主控"),
    ("杜邦線束 R（10 條）", "#2471a3", "-",
     [main_pin(15, "J"), (-80, 66), (92, 66), (104, 66)], 60, "藍紫灰白再多留 5 cm"),
    ("XIAO A（左攝影機，5 條）", "#7d3c98", "--",
     [(-100, 135), (-52, 130), (-52, 80), (-133, 80), main_pin(3, "E")], 140,
     "含底板上面到攝影機約 10 cm"),
    ("XIAO B（右攝影機，5 條）", "#a569bd", "--",
     [(100, 135), (52, 130), (52, 84), (-113, 84), main_pin(3, "M")], 140,
     "含底板上面到攝影機約 10 cm"),
    ("行動電源 USB 線", "#e67e22", "-",
     [(78, 40), (88, 40), (88, 75), (-99, 75), main_pin(2, "S")], 0, "整條 USB 線，夠長就好"),
    ("18 AWG 到驅動板 R", "#922b21", "-", [(140, -45), (140, 52), (128, 52)], 40, "紅黑各一條"),
    ("18 AWG 到驅動板 L", "#922b21", "-",
     [(88, -85), (50, -85), (50, -132), (-50, -132), (-50, -28), (-104, -16)], 40, "紅黑各一條"),
    ("分壓細線（VM → 主控 18,P）", "#a04000", ":",
     [(-104, -16), (-104, 8), main_pin(18, "P")], 0, "和 18 AWG L 一起走，再接上主控板"),
]


def length(pts, extra):
    return sum(hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])) + extra


def main():
    fig, ax = plt.subplots(figsize=(11, 9.6))
    plate.panel(ax, "under", "底板下面的走線（從上面透視）")
    rows = []
    for i, (name, c, ls, pts, extra, note) in enumerate(CABLES):
        xs, ys = zip(*pts)
        ax.plot(xs, ys, ls=ls, color=c, lw=3 if "AWG" in name else 2.2, zorder=6)
        cm = ceil(length(pts, extra) / 10)
        mx, my = pts[len(pts) // 2]
        ax.text(mx, my, f"{i + 1}", fontsize=9, color="w", ha="center", va="center", zorder=7,
                bbox=dict(boxstyle="circle,pad=0.2", fc=c, ec="none"))
        rows.append(f"{i + 1}  {name}：約 {cm} cm（{note}）" if extra else f"{i + 1}  {name}：{note}")
    # motor cables (18 cm, fixed) to their driver board
    ax.plot([-68, -112], [110, 31], color="#555", lw=1.2, ls="-.", zorder=5)   # FL encoder to main
    for (x0, y0), (x1, y1) in [((-68, 110), (-121, 5)), ((-68, -110), (-121, -30)),
                               ((68, 110), (110, 95)), ((68, -110), (110, 45))]:
        ax.plot([x0, x1], [y0, y1], color="#555", lw=1.2, ls="-.", zorder=5)
    rows.append("點虛線：馬達排線（18 cm，直接焊到同側的驅動板）")
    ax.text(-205, -180, "\n".join(rows), fontsize=9, va="top", ha="left",
            bbox=dict(fc="w", ec="#999", alpha=0.92), zorder=8)
    ax.set_ylim(-260, 205)
    fig.text(0.5, 0.015, "長度是規劃路線加兩端接到腳的餘裕，剪之前在車上沿實際路線量。"
             "前面 y 50～95 那條走廊有線束 R、USB 線、XIAO B 三組，用束帶分開固定，"
             "PWM 和編碼器兩小束不綁在一起。", ha="center", fontsize=8.5)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(OUT, dpi=150)
    print("\n".join(rows))
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
