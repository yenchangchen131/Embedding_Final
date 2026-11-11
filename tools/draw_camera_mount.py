"""Assembly sketch of the camera bar and seats (design doc 3.3), to go with the cutting template.

Top left: one seat as the thrower sees it. The flex cable is only about 1 cm, so the XIAO board
stands against the inner side plate, perpendicular to the panel, with the module near that edge.
Top right: side view with the angles. Bottom: the whole bar from above, which camera goes where. Same dimensions as tools/make_camera_mount.py.

    uv run --no-project --with matplotlib --with numpy python tools/draw_camera_mount.py

Writes mechanical/camera_mount_assembly.png.
"""

import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

OUT = Path(__file__).resolve().parent.parent / "mechanical"
FONT = "/Library/Fonts/Arial Unicode.ttf"
T, BASE, HEIGHT, GAP = 5.0, 25.0, 30.0, 24.0
BAR_L, BAR_W, SPACING = 400.0, 40.0, 300.0
A = math.atan2(HEIGHT, BASE)
N = np.array([-math.sin(A), math.cos(A)])  # panel's outward normal in (y, z): camera direction
WOOD, PANEL, CAM, BOARD = "#d9b38c", "#c79a6b", "#333333", "#2f6f3f"


def front_view(f):
    """Seat A as the thrower sees it: panel face-on (foreshortened), module, board beside it."""
    cx = 0.0
    f.add_patch(plt.Rectangle((-70, 0), 140, T, fc=WOOD, ec="k"))
    for side in (-1, 1):  # side plates, edge-on behind the panel
        x0 = cx + side * (GAP / 2 + T / 2)
        f.add_patch(plt.Rectangle((x0 - T / 2, T), T, HEIGHT, fc=WOOD, ec="k"))
    top = T + HEIGHT + N[1] * T
    f.add_patch(plt.Rectangle((cx - GAP / 2 - T, T), GAP + 2 * T, top - T, fc=PANEL, ec="k"))
    mz = T + HEIGHT / 2 + N[1] * T
    f.add_patch(plt.Rectangle((cx - 13, mz - 4), 8, 8, fc=CAM, ec="k"))
    f.add_patch(plt.Circle((cx - 9, mz), 2.2, fc="#777", ec="k"))
    # The flex cable is only about 1 cm (photo 11-11), so the board stands right against the
    # inner side plate, perpendicular to the panel, and the module sits near that edge.
    bx0 = cx - GAP / 2 - T          # outer face of the inner side plate
    f.add_patch(plt.Rectangle((bx0 - 4, T), 4, 17.5, fc=BOARD, ec="k"))
    for z in (T + 3, T + 8, T + 13):  # header pins and the heat sink face outward
        f.plot([bx0 - 4, bx0 - 10], [z, z], color="#999", lw=2)
    f.plot([mx := cx - 9, bx0 + 1, bx0 - 2], [mz, mz + 2, T + 17.5], color="orange", lw=3)
    f.annotate("鏡頭模組：背面貼在面板上，靠板子那一側", (cx - 5, mz + 3), (4, 52),
               arrowprops=dict(arrowstyle="->"), fontsize=10)
    f.annotate("面板（蓋住後面的兩片側板）", (cx + GAP / 2 + 3, T + 10), (24, 30),
               arrowprops=dict(arrowstyle="->"), fontsize=10)
    f.annotate("排線只有約 1 cm，繞過面板邊緣，不要拉緊", (bx0, mz + 1), (-70, 52),
               arrowprops=dict(arrowstyle="->", color="darkorange"), fontsize=10, color="darkorange")
    f.annotate("XIAO 板子立著，貼在側板外面\n（熱熔膠或雙面膠）", (bx0 - 2, T + 10), (-70, 30),
               arrowprops=dict(arrowstyle="->", color=BOARD), fontsize=10, color=BOARD)
    f.annotate("排針、散熱片朝外，不要壓到", (bx0 - 9, T + 3), (-70, 12),
               arrowprops=dict(arrowstyle="->", color="#666"), fontsize=10, color="#666")
    f.annotate("橫條", (60, T / 2), (58, -12), arrowprops=dict(arrowstyle="->"), fontsize=10)
    f.text(0, -26, "鏡頭朝向畫面外、往上 40°（看右邊的側面圖）", ha="center", color="red")
    f.set_xlim(-72, 75)
    f.set_ylim(-30, 62)
    f.set_aspect("equal")
    f.axis("off")
    f.text(-70, -12, "← 往橫條中間", fontsize=9)
    f.set_title("鏡頭 A 的座（從丟的人那邊看過去，單位 mm）")


def top_view(t):
    """The whole bar from above; the thrower is at the bottom of the page."""
    t.add_patch(plt.Rectangle((-BAR_L / 2, 0), BAR_L, BAR_W, fc=WOOD, ec="k"))
    t.plot([0, 0], [-6, BAR_W + 6], "k:", lw=1)
    for name, cx in (("A", SPACING / 2), ("B", -SPACING / 2)):
        t.add_patch(plt.Rectangle((cx - GAP / 2 - T, 0), GAP + 2 * T, BASE, fc=PANEL, ec="k"))
        inner = -np.sign(cx)                     # toward the bar's middle
        t.add_patch(plt.Rectangle((cx + inner * 9 - 4, 8), 8, 8, fc=CAM, ec="k"))
        face = cx + inner * (GAP / 2 + T)        # outer face of the inner side plate
        t.add_patch(plt.Rectangle((min(face, face + inner * 4), 2), 4, 21, fc=BOARD, ec="k"))
        t.text(cx, BAR_W + 10, f"鏡頭 {name}", ha="center", color="red", fontsize=12)
        t.plot([cx, cx], [-6, BAR_W + 4], "k-", lw=0.6)
    t.annotate("", (SPACING / 2, -14), (-SPACING / 2, -14),
               arrowprops=dict(arrowstyle="<->", lw=1))
    t.text(0, -26, f"中心相距 {SPACING:.0f} mm（中心線左右各 {SPACING / 2:.0f}）", ha="center")
    t.text(0, BAR_W + 22, f"橫條 {BAR_L:.0f} × {BAR_W:.0f} mm（從上往下看）", ha="center")
    t.annotate("", (60, -48), (60, -34), arrowprops=dict(arrowstyle="-|>", color="tab:blue", lw=2))
    t.text(70, -50, "丟的人在這邊", color="tab:blue")
    t.text(-BAR_L / 2, -62, "A 在右、B 在左（丟的人面對橫條時看）。座的尖端貼齊靠丟的人那一邊；"
           "XIAO 板子（綠）立著貼在內側的側板外面。",
           fontsize=10)
    t.set_xlim(-210, 210)
    t.set_ylim(-70, 70)
    t.set_aspect("equal")
    t.axis("off")
    t.set_title("整條橫條（俯視）")


def side_view(s):
    s.add_patch(plt.Rectangle((-5, 0), BAR_W + 5, T, fc=WOOD, ec="k"))
    s.add_patch(plt.Polygon([(0, T), (BASE, T), (BASE, T + HEIGHT)], fc=WOOD, ec="k"))
    p0, p1 = np.array([0, T]), np.array([BASE, T + HEIGHT])
    s.add_patch(plt.Polygon([p0, p1, p1 + N * T, p0 + N * T], fc=PANEL, ec="k"))
    mid = (p0 + p1) / 2 + N * T
    u = (p1 - p0) / np.linalg.norm(p1 - p0)
    s.add_patch(plt.Polygon([mid - u * 4, mid + u * 4, mid + u * 4 + N * 4, mid - u * 4 + N * 4],
                            fc=CAM, ec="k"))
    s.add_patch(plt.Rectangle((3, T), 21, 17.5, fc=BOARD, ec="k", alpha=0.45))
    s.text(5, T + 9, "XIAO（在側板旁）", fontsize=8, color="white")
    tip = mid + N * 4
    s.annotate("", tip + N * 30, tip, arrowprops=dict(arrowstyle="-|>", color="red", lw=2))
    s.plot([tip[0], tip[0] - 32], [tip[1], tip[1]], "k--", lw=0.8)
    s.text(tip[0] - 20, tip[1] + 3, "40°", color="red", fontsize=13)
    s.text(tip[0] + N[0] * 30 - 4, tip[1] + N[1] * 30 + 2, "鏡頭朝向", color="red")
    s.text(4, T + 1.3, "50°", fontsize=12)
    s.annotate("鏡頭模組（黑）", mid + u * 4 + N * 4, (34, 56),
               arrowprops=dict(arrowstyle="->"), fontsize=10)
    s.annotate("面板 34 × 39", p1 + N * 3, (34, 46), arrowprops=dict(arrowstyle="->"),
               fontsize=10)
    s.annotate("側板（三角形）\n底 25、高 30", (BASE - 6, T + 8), (34, 24),
               arrowprops=dict(arrowstyle="->"), fontsize=10)
    s.annotate("橫條", (BAR_W - 6, T / 2), (46, -6), arrowprops=dict(arrowstyle="->"), fontsize=10)
    s.annotate("", (-44, -8), (-14, -8), arrowprops=dict(arrowstyle="-|>", color="tab:blue", lw=2))
    s.text(-44, -15, "往丟的人", color="tab:blue")
    s.set_xlim(-50, 66)
    s.set_ylim(-20, 68)
    s.set_aspect("equal")
    s.axis("off")
    s.set_title("一個座的側面（單位 mm）")


def main():
    font_manager.fontManager.addfont(FONT)
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
    plt.rcParams["font.size"] = 11
    fig = plt.figure(figsize=(15, 10))
    gs = fig.add_gridspec(2, 2, height_ratios=(1.25, 1))
    front_view(fig.add_subplot(gs[0, 0]))
    side_view(fig.add_subplot(gs[0, 1]))
    top_view(fig.add_subplot(gs[1, :]))
    fig.text(0.5, 0.015, "鏡頭接在約 1 cm 的軟排線上，可以自己轉：鏡頭模組貼在斜的面板上（薄雙面膠＋邊緣點熱熔膠），"
             "XIAO 板子立著貼在側板外面，排線不要拉緊。", ha="center", fontsize=12)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    OUT.mkdir(exist_ok=True)
    path = OUT / "camera_mount_assembly.png"
    fig.savefig(path, dpi=120)
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
