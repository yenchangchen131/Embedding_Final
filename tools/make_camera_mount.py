"""1:1 cutting template for the camera bar and the two camera seats (design doc 3.3).

Each seat: two right-triangle side plates (base 25 mm, height 30 mm, so the long side is at
50 deg to the base), 24 mm apart, with a panel glued on top of both long sides. (The design doc
puts the panel between the plates; flush with the long side, its lower end would then stick out
below the base, so it sits on top instead.) The OV3660 module hangs on a flex cable and turns
freely (photo 11-11), so the module's back is stuck on the panel, which leans back 50 deg, and the
camera looks up 40 deg. The flex is only about 1 cm, so the XIAO board stands against the inner
side plate's outer face, with its header pins and heat sink facing out.
All parts from the 5 mm basswood plywood left over from the base plate.

Writes mechanical/camera_mount_template.pdf: one A4 page with the side plates and panels at
1:1 (cut out and trace, or glue onto the wood), the bar's dimensions (too long for A4, mark it
with a ruler) and a side view of one seat. Print at actual size and check the 100 mm bar.

    uv run --no-project --with reportlab python tools/make_camera_mount.py
"""

import math
from pathlib import Path

from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas

OUT = Path(__file__).resolve().parent.parent / "mechanical"
T = 5.0                      # plywood thickness, mm
BASE, HEIGHT = 25.0, 30.0    # side plate legs, mm (design doc 3.3)
GAP = 24.0                   # between the side plates (XIAO is 17.5 x 21 mm)
PANEL_W = GAP + 2 * T        # the panel covers both plates
HYP = math.hypot(BASE, HEIGHT)
ANGLE = math.degrees(math.atan2(HEIGHT, BASE))
BAR_L, BAR_W, SPACING = 400.0, 40.0, 300.0
FONT = "ArialUnicode"  # embedded, so printers need no CJK font
FONT_FILE = "/Library/Fonts/Arial Unicode.ttf"


def text(c, x, y, s, size=9):
    c.setFont(FONT, size)
    c.drawString(x * mm, y * mm, s)


def triangle(c, x, y, label):
    """Side plate: right angle at the back-bottom corner (x + BASE, y)."""
    p = c.beginPath()
    p.moveTo(x * mm, y * mm)
    p.lineTo((x + BASE) * mm, y * mm)
    p.lineTo((x + BASE) * mm, (y + HEIGHT) * mm)
    p.close()
    c.drawPath(p, stroke=1, fill=0)
    text(c, x + BASE - 13, y + 3, label, 7)
    c.setFont(FONT, 6)
    c.drawString((x + 1) * mm, (y - 4) * mm, f"底 {BASE:g}")
    c.drawString((x + BASE + 1.5) * mm, (y + HEIGHT / 2) * mm, f"高 {HEIGHT:g}")


def panel(c, x, y, label):
    c.rect(x * mm, y * mm, PANEL_W * mm, HYP * mm)
    text(c, x + 2, y + HYP / 2, label, 7)
    c.setFont(FONT, 6)
    c.drawString((x + 1) * mm, (y - 4) * mm, f"{PANEL_W:g} × {HYP:.0f}")


def main():
    OUT.mkdir(exist_ok=True)
    pdfmetrics.registerFont(TTFont(FONT, FONT_FILE))
    path = OUT / "camera_mount_template.pdf"
    c = canvas.Canvas(str(path), pagesize=A4)
    c.setAuthor("陳彥璋")
    c.setCreator("")
    c.setProducer("")
    c.setTitle("Camera mount template")
    c.setLineWidth(0.5)
    W, H = A4[0] / mm, A4[1] / mm

    text(c, 15, H - 18, "攝影機座和橫條切割圖（5 mm 椴木合板）", 14)
    text(c, 15, H - 25, "列印選「實際大小」（100%），印完量下面這條線要是 100 mm。沿線外側鋸，再用砂紙磨到線。", 9)
    c.line(15 * mm, (H - 32) * mm, 115 * mm, (H - 32) * mm)
    for x in (15, 115):
        c.line(x * mm, (H - 34) * mm, x * mm, (H - 30) * mm)
    text(c, 118, H - 33, "100 mm", 8)

    # 1:1 parts; the side view sits beside the panels to keep the page short
    text(c, 15, H - 45, "一、零件（1:1）：側板 4 片、面板 2 片", 11)
    y = H - 85
    for i in range(4):
        triangle(c, 20 + i * 40, y, f"側板{i + 1}")
    y -= 50
    for i in range(2):
        panel(c, 20 + i * 40, y, f"面板{i + 1}")

    # side view of one seat, 1:1
    ox, oy = 150, y
    c.setDash(2, 2)
    c.rect((ox - 10) * mm, (oy - T) * mm, (BASE + 30) * mm, T * mm)   # bar, end-on
    c.setDash()
    p = c.beginPath()
    p.moveTo(ox * mm, oy * mm)
    p.lineTo((ox + BASE) * mm, oy * mm)
    p.lineTo((ox + BASE) * mm, (oy + HEIGHT) * mm)
    p.close()
    c.drawPath(p, stroke=1, fill=0)
    # panel on top of the long side
    a = math.atan2(HEIGHT, BASE)
    nx, ny = -math.sin(a), math.cos(a)            # outward normal of the long side
    x0, y0, x1, y1 = ox, oy, ox + BASE, oy + HEIGHT
    p = c.beginPath()
    p.moveTo(x0 * mm, y0 * mm)
    p.lineTo(x1 * mm, y1 * mm)
    p.lineTo((x1 + nx * T) * mm, (y1 + ny * T) * mm)
    p.lineTo((x0 + nx * T) * mm, (y0 + ny * T) * mm)
    p.close()
    c.setFillGray(0.85)
    c.drawPath(p, stroke=1, fill=1)
    c.setFillGray(0)
    # camera direction: along the outward normal, 40 deg above horizontal, toward the thrower (left)
    mx, my = (x0 + x1) / 2 + nx * T, (y0 + y1) / 2 + ny * T
    c.setLineWidth(1)
    c.line(mx * mm, my * mm, (mx + nx * 22) * mm, (my + ny * 22) * mm)
    c.setLineWidth(0.5)
    text(c, mx + nx * 22 - 20, my + ny * 22 + 2, "鏡頭朝上 40°", 8)
    text(c, ox - 34, oy - 3, "← 丟的人", 8)
    text(c, ox + BASE + 3, oy + 10, "側板", 8)
    text(c, ox + 6, oy + HEIGHT + 6, "面板（灰）＋鏡頭模組", 8)
    text(c, ox - 30, oy - T - 6, "二、一個座的側視圖（1:1），虛線是橫條", 8)

    y -= 18
    text(c, 15, y, f"側板斜邊和底邊夾 {ANGLE:.1f}°。4 片疊在一起夾緊後一起鋸、一起磨，角度才會一樣。", 9)
    text(c, 15, y - 6, f"面板 {PANEL_W:g} × {HYP:.0f} mm：蓋在兩片側板的斜邊上（側板間隔 {GAP:g} mm）。", 9)
    text(c, 15, y - 12, "組裝：兩片側板立在橫條上、間隔 24 mm，面板蓋在斜邊上，用木工膠或熱熔膠黏；乾了再黏到橫條上。", 9)
    text(c, 15, y - 18, "黏好用手機水平儀量面板：和桌面夾 50°（鏡頭朝上 40°），差 2～3° 沒關係。", 9)
    text(c, 15, y - 24, "鏡頭模組背面用薄雙面膠貼在面板上、靠內側；XIAO 板子立著貼在內側側板外面（排線只有約 1 cm），", 9)
    text(c, 15, y - 30, "排針朝外；排線不要拉緊。校正後鏡頭不能再動，泡棉膠太軟，用薄雙面膠或邊緣點熱熔膠。組裝圖見 camera_mount_assembly.png。", 9)

    # bar, not to scale
    oy = y - 34
    text(c, 15, oy - 10, f"三、橫條（不是 1:1，用尺量）：{BAR_L:g} × {BAR_W:g} mm", 11)
    s = 0.42                                       # drawing scale
    bx, by = 15 + (W - 30 - BAR_L * s) / 2, oy - 37
    c.rect(bx * mm, by * mm, BAR_L * s * mm, BAR_W * s * mm)
    cx = bx + BAR_L * s / 2
    c.setDash(1, 2)
    c.line(cx * mm, (by - 3) * mm, cx * mm, (by + BAR_W * s + 3) * mm)
    c.setDash()
    for side in (-1, 1):
        sx = cx + side * SPACING / 2 * s
        c.rect((sx - PANEL_W / 2 * s) * mm, (by + (BAR_W - BASE) * s) * mm,
               PANEL_W * s * mm, BASE * s * mm, fill=0)
        c.line(sx * mm, (by - 3) * mm, sx * mm, (by + BAR_W * s + 3) * mm)
    text(c, cx - 8, by - 7, "中心線", 7)
    text(c, cx - SPACING / 2 * s - 18, by + BAR_W * s + 5, f"座的中心距 {SPACING:g} mm（中心線左右各 {SPACING / 2:g}）", 8)
    text(c, bx - 2, by - 12, "上面是丟的人那一側。兩個座的前端（三角形尖的那頭）都貼齊橫條上緣，面板才會朝同一個方向。", 8)
    text(c, bx - 2, by - 18, "鎖桶口的 M4 孔等桶子到了再鑽。5 mm 太軟的話，同樣的橫條黏兩層（10 mm）。", 8)
    text(c, bx - 2, by - 24, "程式裡 A 在鏡頭的左手邊（丟的人看是右邊）。", 8)

    c.showPage()
    c.save()
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
