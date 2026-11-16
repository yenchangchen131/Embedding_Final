"""1:1 drilling template for the 300 x 300 mm base plate, from the layout in make_plate_layout.py.

The plate is larger than A3, so each page holds one quarter: lay the page on the plate with its
two thick edges flush with a corner of the plate. Pages 1-4 are for the top face: the holes
that go through the plate (bin bolts, camera cable holes, zip tie holes, switch cutout) and the
camera seats. Pages 5-8 are for the underside after turning the plate over about its
front-back axis (the front edge stays in front), so they are mirrored left-right: the same
through holes, which must line up with the ones already drilled, plus the outlines of the motor
mounts, power bank, battery box, perfboards and power parts. Screw holes of those parts are
not drawn: put the part on its outline and mark through its own holes.

Writes mechanical/plate_template.pdf. Print at actual size and check the 100 mm line.

    uv run --no-project --with matplotlib --with reportlab python tools/make_plate_template.py
"""

import sys
from pathlib import Path

from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_plate_layout as L

OUT = Path(__file__).resolve().parent.parent / "mechanical" / "plate_template.pdf"
FONT = "ArialUnicode"
H = L.H
OX, OY = 30.0, 95.0          # page position of the quarter's lower-left corner, mm
BOLT_D, TIE_D = 4.5, 5.0
BIN_FOOT_IN = L.BIN_BOTTOM - 4.0   # the bin's foot ring is 4 mm wide, 2 mm high (11-16)

# motor mount faces on the plate, centred on the axles, flush with the side edges
BRACKETS = [(sx * H - (L.BRACKET[0] if sx > 0 else 0), sy * L.AXLE_Y - L.BRACKET[1] / 2,
             *L.BRACKET) for sx in (1, -1) for sy in (1, -1)]
UNDER = [p for p in L.PARTS if p[5] == "under" and p[0] != "馬達"]
TOP = [p for p in L.PARTS if p[5] == "top" and p[0] != "開關"]
SWITCH = next(p for p in L.PARTS if p[0] == "開關")
CORNER = {(1, 1): "右前角", (-1, 1): "左前角", (1, -1): "右後角", (-1, -1): "左後角"}


def text(c, x, y, s, size=8):
    c.setFont(FONT, size)
    c.drawString(x * mm, y * mm, s)


def page(c, sx, sy, under):
    """One quarter: x in sx*[0, H], y in sy*[0, H]; under = seen from below (x mirrored)."""
    m = -1 if under else 1
    xa = min(0, m * sx * H)

    def P(x, y):                       # plate mm -> page mm
        return OX + (m * x - xa), OY + (y - min(0, sy * H))

    def inside(x, y, r=0):
        px, py = m * x - xa, y - min(0, sy * H)
        return -r < px < H + r and -r < py < H + r

    def rect(x0, y0, w, h, label, dash=False):
        xs = sorted([P(x0, y0)[0], P(x0 + w, y0)[0]])
        ys = sorted([P(x0, y0)[1], P(x0, y0 + h)[1]])
        lo_x, hi_x = max(xs[0], OX), min(xs[1], OX + H)
        lo_y, hi_y = max(ys[0], OY), min(ys[1], OY + H)
        if lo_x >= hi_x or lo_y >= hi_y:
            return
        c.setDash(3, 2) if dash else c.setDash()
        c.rect(lo_x * mm, lo_y * mm, (hi_x - lo_x) * mm, (hi_y - lo_y) * mm)
        c.setDash()
        for i, line in enumerate(label.split("\n")):
            text(c, lo_x + 1.5, hi_y - 4 - 3.5 * i, line, 7)

    def hole(x, y, d, label=""):
        if not inside(x, y, 0.01):   # holes on a centre line show on both pages
            return
        px, py = P(x, y)
        c.circle(px * mm, py * mm, d / 2 * mm)
        c.line((px - d) * mm, py * mm, (px + d) * mm, py * mm)
        c.line(px * mm, (py - d) * mm, px * mm, (py + d) * mm)
        if label:
            text(c, px + d / 2 + 1, py + 1, label, 6.5)

    face = "底板下面（翻面後）" if under else "底板上面"
    text(c, 15, 280, f"底板孔位 1:1　{face}　{CORNER[(sx, sy)]}", 13)
    text(c, 15, 273, "列印選「實際大小」（100%），先量下面這條線是 100 mm。"
         "粗線對齊底板的兩個邊，虛線是中心線。", 8.5)
    c.setLineWidth(0.6)
    c.line(15 * mm, 266 * mm, 115 * mm, 266 * mm)
    text(c, 117, 265, "100 mm", 8)
    if under:
        text(c, 15, 259, "翻面時以前後方向為軸翻，前緣還在前面；左右因此對調，這頁已經左右鏡像。", 8.5)
        text(c, 15, 253, "通孔要和上面鑽好的孔對得上，對不上先查哪裡量錯。零件放在框裡，從零件的孔畫記號再鑽。", 8.5)
    else:
        text(c, 15, 259, "這頁的孔都鑽穿。開關照實際大小開方孔。攝影機座的框是黏的位置，不鑽。"
             "桶子螺絲每顆墊 2 mm（和桶底的腳一樣高）。", 8.5)

    # plate edges (thick) and centre lines (dashed)
    x_edge = P(sx * H, 0)[0]
    y_edge = P(0, sy * H)[1]
    x_mid, y_mid = P(0, 0)
    c.setLineWidth(1.6)
    c.line(x_edge * mm, OY * mm, x_edge * mm, (OY + H) * mm)
    c.line(OX * mm, y_edge * mm, (OX + H) * mm, y_edge * mm)
    c.setLineWidth(0.4)
    c.setDash(4, 3)
    c.line(x_mid * mm, OY * mm, x_mid * mm, (OY + H) * mm)
    c.line(OX * mm, y_mid * mm, (OX + H) * mm, y_mid * mm)
    c.setDash()
    side = "右" if sx > 0 else "左"
    end = "前" if sy > 0 else "後"
    text(c, x_edge + (1.5 if x_edge > x_mid else -22), (OY + H / 2), f"{side}邊（輪子側）", 8)
    text(c, OX + H / 2 - 8, y_edge + (1.5 if y_edge > y_mid else -4.5),
         f"{end}緣" + ("（丟的人）" if sy > 0 else ""), 8)
    text(c, x_mid + (1 if x_mid < x_edge else -16), OY + H / 2 + 6, "中心線", 7)

    for bx, by in L.BOLTS:
        hole(bx, by, BOLT_D, "桶子 M4")
    for name, x, y, r in L.HOLES:
        hole(x, y, 2 * r, name)
    for x, y in L.TIES:
        hole(x, y, TIE_D, "束帶")
    rect(*SWITCH[1:5], "開關（開方孔）")
    if under:
        for b in BRACKETS:
            rect(*b, "馬達座")
        for name, x0, y0, w, h, *_ in UNDER:
            rect(x0, y0, w, h, name, dash=True)
    else:
        for name, x0, y0, w, h, *_ in TOP:
            rect(x0, y0, w, h, name)
        # bin footprint arc, for checking the bolts sit inside the foot ring
        c.saveState()
        clip = c.beginPath()
        clip.rect(OX * mm, OY * mm, H * mm, H * mm)
        c.clipPath(clip, stroke=0, fill=0)
        c.setDash(2, 2)
        for r in (L.BIN_BOTTOM, BIN_FOOT_IN):
            c.circle(x_mid * mm, y_mid * mm, r * mm, stroke=1, fill=0)
        c.restoreState()
        text(c, 15, 85, f"虛線圓：桶底外緣 Ø{2 * L.BIN_BOTTOM:.0f} 和腳圈內緣 Ø{2 * BIN_FOOT_IN:.0f}"
             "，桶子螺絲要在腳圈裡面。圓超出這一頁的部分不畫。", 8)
    c.showPage()


def main():
    pdfmetrics.registerFont(TTFont(FONT, L.FONT_FILE))
    c = canvas.Canvas(str(OUT), pagesize=A4)
    c.setAuthor("陳彥璋")
    c.setCreator("")
    c.setProducer("")
    c.setTitle("Base plate template")
    for under in (False, True):
        for sy in (1, -1):
            for sx in ((-1, 1) if not under else (1, -1)):
                page(c, sx, sy, under)
    c.save()
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
