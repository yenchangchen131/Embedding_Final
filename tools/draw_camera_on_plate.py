"""Assembly sketch of the camera seats on the base plate's front corners (11-16 layout).

Replaces the bar version (draw_camera_mount.py) for placement; the seat itself is the same
(make_camera_mount.py: side plates 25 x 30, 24 mm apart, panel 34 x 39 on the long sides).
Left: plate front from above, where each seat, board and cable hole goes. Middle: side view of one
seat at the front edge. Right: seat A as the thrower sees it. Positions from make_plate_layout.py.

    uv run --no-project --with matplotlib --with numpy python tools/draw_camera_on_plate.py

Writes mechanical/camera_on_plate.png.
"""

import math
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, Polygon, Rectangle

OUT = Path(__file__).resolve().parent.parent / "mechanical"
FONT = "/Library/Fonts/Arial Unicode.ttf"
T, BASE, HEIGHT, GAP = 5.0, 25.0, 30.0, 24.0
SEAT_W = GAP + 2 * T               # 34, along the front edge
CAM_X, FRONT = 130.0, 150.0        # lens centres 260 apart; plate front edge y = 150
HOLE = (100.0, 135.0, 5.0)         # XIAO cable hole (x, y, r)
A = math.atan2(HEIGHT, BASE)
SETBACK = T * math.sin(A)          # pull the tip back so the panel's lower edge is flush (3.8)
WOOD, PANEL, CAM, BOARD, PLATE = "#d9b38c", "#c79a6b", "#333333", "#2f6f3f", "#f5ede0"


def top_view(ax):
    ax.add_patch(Rectangle((-150, 60), 300, 90, fc=PLATE, ec="k", lw=1.5))
    ax.text(0, 70, "底板前緣附近（往後還有 210 mm）", ha="center", fontsize=10, color="#666")
    for sx, name in ((-1, "A"), (1, "B")):
        cx = sx * CAM_X
        y0 = FRONT - SETBACK - BASE
        # two side plates and the panel above them, seen from the top
        for px in (cx - SEAT_W / 2, cx + SEAT_W / 2 - T):
            ax.add_patch(Rectangle((px, y0), T, BASE, fc=WOOD, ec="k"))
        ax.add_patch(Rectangle((cx - SEAT_W / 2, y0 + 2), SEAT_W, BASE - 2, fc=PANEL, ec="k",
                               alpha=0.55))
        # lens module near the inner edge, board on the inner plate's outer face
        inner = cx - sx * SEAT_W / 2
        ax.add_patch(Rectangle((inner + sx * 3 - (8 if sx < 0 else 0), FRONT - 16), 8, 8,
                               fc=CAM, ec="k"))
        ax.add_patch(Rectangle((inner if sx < 0 else inner - 2.5, y0 + 2), 2.5, 21, fc=BOARD,
                               ec="k"))
        hx = sx * HOLE[0]
        ax.add_patch(Circle((hx, HOLE[1]), HOLE[2], fc="white", ec="k"))
        ax.annotate("", (cx, FRONT + 22), (cx, FRONT - 6),
                    arrowprops=dict(arrowstyle="->", color="red", lw=2))
        ax.text(cx, FRONT + 26, f"鏡頭 {name}", ha="center", color="red", fontsize=13,
                weight="bold")
    ax.plot([-CAM_X, CAM_X], [92, 92], "k-", lw=0.8)
    for x in (-CAM_X, CAM_X):
        ax.plot([x, x], [88, 96], "k-", lw=0.8)
    ax.text(0, 95, "鏡頭中心相距 260 mm（中心線左右各 130）", ha="center", fontsize=10)
    ax.plot([0, 0], [60, 150], "k:", lw=0.8)
    ax.annotate("丟的人在這邊", (0, 200), (0, 170), ha="center", fontsize=12, color="#1f6fb2",
                arrowprops=dict(arrowstyle="->", color="#1f6fb2", lw=1.5))
    # callouts for seat A
    ax.annotate("XIAO 板子（綠）立著貼在\n內側側板的外面，排針朝中間",
                (-CAM_X + SEAT_W / 2 + 2, 135), (-75, 112), fontsize=9, color=BOARD,
                arrowprops=dict(arrowstyle="->", color=BOARD))
    ax.annotate("鏡頭模組（黑）貼在面板上、\n靠內側那一邊", (-CAM_X + 8, FRONT - 10), (-95, 172),
                fontsize=9, arrowprops=dict(arrowstyle="->"))
    ax.annotate("線孔 Ø10：杜邦線從這裡穿到底板下面，\n接洞洞板 1 的 5 針排針", (96, 131), (15, 108),
                fontsize=9, arrowprops=dict(arrowstyle="->"))
    ax.set_title("一、俯視：底板前面兩個角（單位 mm）", fontsize=13)
    ax.set_xlim(-175, 175)
    ax.set_ylim(55, 210)
    ax.set_aspect("equal")
    ax.axis("off")


def side_view(ax):
    # plate top at z = 0, front edge at y = 0 (thrower to the left, so y grows to the left)
    ax.add_patch(Rectangle((0, -5), 75, 5, fc=PLATE, ec="k"))
    ax.text(40, -12, "底板（5 mm）", ha="center", fontsize=9)
    ax.plot([0, 0], [-22, 45], "b--", lw=0.8)
    ax.text(1, -22, "底板前緣", ha="left", fontsize=9, color="b")
    tip = SETBACK
    tri = [(tip, 0), (tip + BASE, 0), (tip + BASE, HEIGHT)]
    ax.add_patch(Polygon(tri, fc=WOOD, ec="k"))
    nx, nz = -math.sin(A), math.cos(A)
    p0, p1 = (tip, 0), (tip + BASE, HEIGHT)
    ax.add_patch(Polygon([p0, p1, (p1[0] + nx * T, p1[1] + nz * T), (p0[0] + nx * T, p0[1] + nz * T)],
                         fc=PANEL, ec="k"))
    # lens module on the panel, looking along the normal
    mx, mz = tip + BASE * 0.55 + nx * T, HEIGHT * 0.55 + nz * T
    ux, uz = math.cos(A), math.sin(A)
    ax.add_patch(Polygon([(mx - ux * 4, mz - uz * 4), (mx + ux * 4, mz + uz * 4),
                          (mx + ux * 4 + nx * 4, mz + uz * 4 + nz * 4),
                          (mx - ux * 4 + nx * 4, mz - uz * 4 + nz * 4)], fc=CAM, ec="k"))
    ax.annotate("", (mx + nx * 40, mz + nz * 40), (mx + nx * 4, mz + nz * 4),
                arrowprops=dict(arrowstyle="->", color="red", lw=2))
    ax.plot([mx + nx * 4, mx + nx * 4 - 30], [mz + nz * 4] * 2, "k--", lw=0.8)
    ax.text(mx - 26, mz + 10, "40°", color="red", fontsize=13)
    ax.text(mx + nx * 40 - 2, mz + nz * 40 + 3, "鏡頭朝向：往前、往上 40°", color="red",
            fontsize=10, ha="center")
    ax.text(tip + 4, 3, "50°", fontsize=10)
    ax.text(tip + BASE + 2, 12, "側板\n底 25、高 30", fontsize=9)
    ax.annotate("面板 34 × 39\n蓋在兩片側板斜邊上", (tip + BASE * 0.85 + nx * T, HEIGHT * 0.85 + nz * T),
                (tip + BASE + 2, 40), fontsize=9, arrowprops=dict(arrowstyle="->"))
    ax.annotate(f"尖端離前緣 {SETBACK:.0f} mm，\n面板下緣才會和前緣切齊", (tip, 0), (-52, -30),
                fontsize=9, arrowprops=dict(arrowstyle="->"))
    ax.annotate("", (-40, 60), (-5, 60), arrowprops=dict(arrowstyle="->", color="#1f6fb2", lw=1.5))
    ax.text(-22, 63, "往丟的人", ha="center", color="#1f6fb2", fontsize=10)
    ax.set_title("二、側視：一個座（丟的人在左邊）", fontsize=13)
    ax.set_xlim(-55, 75)
    ax.set_ylim(-35, 75)
    ax.set_aspect("equal")
    ax.axis("off")


def front_view(ax):
    """Seat A from the thrower: panel foreshortened to 39 * sin(50) tall."""
    h = BASE / math.cos(A) * math.sin(A) + T * math.cos(A)   # visible panel height ~33
    ax.add_patch(Rectangle((-150, -5), 70, 5, fc=PLATE, ec="k"))
    x0 = -CAM_X - SEAT_W / 2
    ax.add_patch(Rectangle((x0, 0), SEAT_W, h, fc=PANEL, ec="k"))
    ax.add_patch(Rectangle((x0 + SEAT_W - 13, h * 0.45), 9, 9, fc=CAM, ec="k"))
    ax.add_patch(Circle((x0 + SEAT_W - 8.5, h * 0.45 + 4.5), 2.5, fc="#777", ec="k"))
    bx = x0 + SEAT_W
    ax.add_patch(Rectangle((bx, 0), 3, 22, fc=BOARD, ec="k"))
    for z in (4, 9, 14):
        ax.plot([bx + 3, bx + 9], [z, z], color="#888", lw=2)
    ax.plot([bx - 4, bx + 1], [h * 0.45 + 6, 22], color="orange", lw=2.5)
    ax.text(-150, 48, "鏡頭 A 的座（丟的人看過來）", fontsize=11)
    ax.annotate("排線約 1 cm，不要拉緊", (bx - 1, 18), (-120, 40), fontsize=9, color="#d07000",
                arrowprops=dict(arrowstyle="->", color="#d07000"))
    ax.annotate("XIAO 立著，排針朝\n車子中間（左邊）", (bx + 3, 6), (-100, -16), fontsize=9,
                color=BOARD, arrowprops=dict(arrowstyle="->", color=BOARD))
    ax.annotate("底板角落", (-150, -2.5), (-175, -16), fontsize=9,
                arrowprops=dict(arrowstyle="->"))
    ax.set_title("三、正面：丟的人看過來", fontsize=13)
    ax.set_xlim(-180, -70)
    ax.invert_xaxis()   # the thrower faces the car, so the car's -x side is on their right
    ax.set_ylim(-25, 55)
    ax.set_aspect("equal")
    ax.axis("off")


def main():
    font_manager.fontManager.addfont(FONT)
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
    fig = plt.figure(figsize=(18, 10))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.1, 1])
    top_view(fig.add_subplot(gs[0, :]))
    side_view(fig.add_subplot(gs[1, 0]))
    front_view(fig.add_subplot(gs[1, 1]))
    fig.text(0.5, 0.02, "A 在丟的人的右手邊（= 鏡頭的左手邊，程式的 +y）。俯視圖上方是丟的人；"
             "從丟的人看過來左右相反。", ha="center", fontsize=11)
    OUT.mkdir(exist_ok=True)
    path = OUT / "camera_on_plate.png"
    fig.savefig(path, dpi=110, bbox_inches="tight")
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
