"""Motor power wiring without the protection board (decided 2026-11-30).

Battery box + -> 7.5 A fuse -> rocker switch -> two red 18 AWG to the VM pins and the thin
divider wire to the main board; battery box - -> two black 18 AWG to the GND pins.

    uv run --no-project --with matplotlib python tools/make_power_wiring.py
"""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch

OUT = Path(__file__).resolve().parent.parent / "mechanical" / "power_wiring_no_protection.png"
FONT_FILE = "/Library/Fonts/Arial Unicode.ttf"
font_manager.fontManager.addfont(FONT_FILE)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT_FILE).get_name()

RED, BLACK, YELLOW = "#d62728", "#222222", "#d4a017"


def box(ax, x, y, w, h, text, fc="#eef2f6", ec="#333333", size=15):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.15",
                                fc=fc, ec=ec, lw=1.6))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=size)


def wire(ax, pts, color, lw=4.0):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, solid_capstyle="round", solid_joinstyle="round")


def arrow_end(ax, x, y, color):
    ax.annotate("", xy=(x + 0.25, y), xytext=(x, y),
                arrowprops=dict(arrowstyle="-|>", color=color, lw=2, mutation_scale=18))


def dot(ax, x, y, color):
    ax.plot([x], [y], "o", color=color, ms=11, mec="white", mew=1.5, zorder=5)


def main():
    fig, ax = plt.subplots(figsize=(16, 9.6), dpi=110)
    ax.set_xlim(0, 16)
    ax.set_ylim(0, 9.6)
    ax.axis("off")

    ax.text(0.3, 9.15, "馬達電源接線（不接保護板，2026-11-30）", fontsize=24)
    ax.text(0.3, 8.65, "電池全部拿出來、保險絲拔掉再焊。紅、黑 18 AWG 都要焊，不用扭的；"
            "分線處先扭在一起上錫，再用電火布包。", fontsize=13.5, color="#444444")

    # battery box
    box(ax, 0.4, 3.6, 2.6, 2.6, "電池盒\n3 × 18650 串聯\n11.1 V（充飽 12.6 V）", fc="#f9e0e0", size=14)
    ax.text(3.1, 5.75, "+", fontsize=20, color=RED)
    ax.text(3.1, 3.75, "−", fontsize=20, color=BLACK)

    # positive path
    y_pos = 5.6
    wire(ax, [(3.0, y_pos), (4.3, y_pos)], RED)
    box(ax, 4.3, y_pos - 0.45, 2.0, 0.9, "7.5 A 保險絲", size=14)
    wire(ax, [(6.3, y_pos), (7.4, y_pos)], RED)
    box(ax, 7.4, y_pos - 0.45, 2.0, 0.9, "船型開關", size=14)
    wire(ax, [(9.4, y_pos), (10.2, y_pos)], RED)
    dot(ax, 10.2, y_pos, RED)
    ax.text(10.2, y_pos - 0.45, "分線點", ha="center", fontsize=12, color="#555555")

    wire(ax, [(10.2, y_pos), (10.2, 7.3), (11.0, 7.3)], RED)
    arrow_end(ax, 11.0, 7.3, RED)
    ax.text(11.35, 7.3, "紅 18 AWG → 驅動板 R 的 VM（O,c1，右排第 1 支）約 15 cm",
            va="center", fontsize=14)
    wire(ax, [(10.2, y_pos), (10.2, 6.45), (11.0, 6.45)], RED)
    arrow_end(ax, 11.0, 6.45, RED)
    ax.text(11.35, 6.45, "紅 18 AWG → 驅動板 L 的 VM（J,18，右排第 1 支）約 39 cm",
            va="center", fontsize=14)
    wire(ax, [(10.2, y_pos), (11.0, y_pos)], YELLOW, lw=2.2)
    arrow_end(ax, 11.0, y_pos, YELLOW)
    ax.text(11.35, y_pos, "黃色細線 → 主控板 18,P（電池分壓，GPIO 1 量電壓）",
            va="center", fontsize=14)

    # negative path
    y_neg = 3.8
    wire(ax, [(3.0, y_neg), (10.2, y_neg)], BLACK)
    dot(ax, 10.2, y_neg, BLACK)
    ax.text(10.0, y_neg + 0.2, "分線點", ha="right", fontsize=12, color="#555555")
    wire(ax, [(10.2, y_neg), (10.2, 4.45), (11.0, 4.45)], BLACK)
    arrow_end(ax, 11.0, 4.45, BLACK)
    ax.text(11.35, 4.45, "黑 18 AWG → 驅動板 R 的 GND（O,c3，右排第 3 支）約 15 cm",
            va="center", fontsize=14)
    wire(ax, [(10.2, y_neg), (10.2, 3.15), (11.0, 3.15)], BLACK)
    arrow_end(ax, 11.0, 3.15, BLACK)
    ax.text(11.35, 3.15, "黑 18 AWG → 驅動板 L 的 GND（J,16，右排第 3 支）約 39 cm",
            va="center", fontsize=14)

    notes = [
        "• 電池盒原本的紅黑線比 18 AWG 細就剪掉，在盒子頭尾的端子直接焊 18 AWG。",
        "• 開關之後要裝到車頂（底板上面），保險絲到開關、開關到分線點的線多留約 15 cm，裝好再剪。",
        "• 主控 GND 已經經線束 L、R 的黑線和驅動板 GND 相通（共地），不用另外接。",
        "• 沒有保護板：沒有過放電保護。程式要低於 9.9 V 停車；每次用之前三節各量一次，"
        "差超過 0.1 V 先充到一樣；用完關開關。",
        "• 焊完檢查：① 不放電池，VM 對 GND 不是 0 Ω ② 放電池、開開關，兩塊板 VM 約 11～12.6 V，"
        "GPIO 1 約電池電壓 1/6。",
    ]
    for i, n in enumerate(notes):
        ax.text(0.3, 2.2 - i * 0.42, n, fontsize=13.5)

    fig.savefig(OUT, bbox_inches="tight", facecolor="white")
    print(OUT)


if __name__ == "__main__":
    main()
