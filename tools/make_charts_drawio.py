"""IDEF0 and GRAFCET drawings of the catching bin (design doc 6.1, 6.2), drawn like the course's
Visio templates (PPT/IDEF0_Grafcet_繪圖範本): parallelograms with the number at the lower left,
Times New Roman with 標楷體, thin transition bars, sub-GRAFCETs as boxes with inner side lines.

    uv run --no-project python tools/make_charts_drawio.py
    # then export the PNGs (draw.io desktop's CLI):
    tools/export_charts.sh

Writes diagrams/idef0.drawio, diagrams/grafcet.drawio and diagrams/system.drawio (hardware blocks). The step numbers, conditions and function
names follow firmware/car/g0.h, g2.h and firmware/trash_detect/g1.h. If a .drawio is later edited
by hand in draw.io, that file becomes the source; do not run this again over it.
"""

import html
import os

FONT = "Times New Roman,DFKai-SB,BiauKaiTC"
LW = 1.3
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")


def esc(s):
    return html.escape(s, quote=True)


class Page:
    def __init__(self, pid, name, w, h):
        self.pid, self.name, self.w, self.h = pid, name, w, h
        self.cells = []
        self.n = 0

    def nid(self):
        self.n += 1
        return f"{self.pid}-{self.n}"

    def cell(self, style, value="", geo=None, parent="1", vertex=True, src=None, tgt=None,
             points=None, sp=None, tp=None):
        cid = self.nid()
        a = f'id="{cid}" parent="{parent}" style="{style}" value="{esc(value)}"'
        if vertex:
            x, y, w, h = geo
            self.cells.append(f'<mxCell {a} vertex="1"><mxGeometry x="{x:.1f}" y="{y:.1f}" '
                              f'width="{w:.1f}" height="{h:.1f}" as="geometry" /></mxCell>')
        else:
            st = (f' source="{src}"' if src else "") + (f' target="{tgt}"' if tgt else "")
            inner = ""
            if sp:
                inner += f'<mxPoint x="{sp[0]:.1f}" y="{sp[1]:.1f}" as="sourcePoint" />'
            if tp:
                inner += f'<mxPoint x="{tp[0]:.1f}" y="{tp[1]:.1f}" as="targetPoint" />'
            if points:
                inner += '<Array as="points">' + "".join(
                    f'<mxPoint x="{px:.1f}" y="{py:.1f}" />' for px, py in points) + "</Array>"
            self.cells.append(f'<mxCell {a} edge="1"{st}><mxGeometry relative="1" as="geometry">'
                              f"{inner}</mxGeometry></mxCell>")
        return cid

    # ---- common pieces ----
    def text(self, x, y, label, align="left", fs=19, w=None, h=None):
        """Label anchored at (x, y): left edge, right edge or center, vertical middle."""
        lines = label.count("<br>") + 1
        h = h or 26 * lines
        w = w or 20
        if align == "left":
            gx = x
        elif align == "right":
            gx = x - w
        else:
            gx = x - w / 2
        style = (f"text;html=1;align={align};verticalAlign=middle;fontFamily={FONT};fontSize={fs};"
                 "fontColor=#000000;spacing=0;spacingLeft=0;spacingRight=0;whiteSpace=nowrap;"
                 "overflow=visible;")
        return self.cell(style, label, (gx, y - h / 2, w, h))

    def line(self, pts, arrow=False, dashed=False, width=LW):
        """Free polyline through pts (no source or target cells)."""
        style = ("html=1;rounded=0;" + ("endArrow=block;endFill=1;endSize=7;" if arrow else "endArrow=none;")
                 + f"strokeColor=#000000;strokeWidth={width};edgeStyle=none;"
                 + ("dashed=1;dashPattern=5 4;" if dashed else ""))
        return self.cell(style, vertex=False, sp=pts[0], tp=pts[-1], points=pts[1:-1])

    def link(self, src, tgt, exit_, entry, arrow=True, points=None, dashed=False, width=LW):
        style = ("html=1;rounded=0;" + ("endArrow=block;endFill=1;endSize=7;" if arrow else "endArrow=none;")
                 + f"strokeColor=#000000;strokeWidth={width};edgeStyle=none;"
                 + ("dashed=1;dashPattern=5 4;" if dashed else ""))
        if exit_:
            style += f"exitX={exit_[0]:.4f};exitY={exit_[1]:.4f};exitDx=0;exitDy=0;exitPerimeter=0;"
        if entry:
            style += f"entryX={entry[0]:.4f};entryY={entry[1]:.4f};entryDx=0;entryDy=0;entryPerimeter=0;"
        return self.cell(style, vertex=False, src=src, tgt=tgt, points=points)

    def xml(self):
        body = "\n".join(self.cells)
        return (f'<diagram id="{self.pid}" name="{esc(self.name)}"><mxGraphModel grid="0" gridSize="10" '
                f'guides="1" tooltips="1" connect="1" arrows="1" fold="1" page="1" pageScale="1" '
                f'pageWidth="{self.w}" pageHeight="{self.h}" background="#FFFFFF" math="0" shadow="0">'
                f'<root><mxCell id="0" /><mxCell id="1" parent="0" />\n{body}\n</root></mxGraphModel></diagram>')


def write(path, pages):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(f'<mxfile host="Electron" pages="{len(pages)}">\n')
        for p in pages:
            f.write(p.xml() + "\n")
        f.write("</mxfile>\n")


# =====================================================================================
# IDEF0
# =====================================================================================

SIZE = 0.125  # slant of the boxes, as in the template


class Box:
    """An IDEF0 parallelogram; points on its edges by fraction (fy from the top, fx along)."""

    def __init__(self, page, x, y, w, h, label, num, fs=22, num_fs=17, size=SIZE):
        self.p, self.x, self.y, self.w, self.h, self.size = page, x, y, w, h, size
        off = size * w
        style = (f"shape=parallelogram;perimeter=parallelogramPerimeter;fixedSize=0;size={size};"
                 f"whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#000000;strokeWidth={LW};"
                 f"fontFamily={FONT};fontSize={fs};fontColor=#000000;"
                 f"spacingLeft={off * 0.6:.0f};spacingRight={off * 0.6:.0f};spacingBottom=8;")
        self.id = page.cell(style, label, (x, y, w, h))
        # number at the lower left, inside the box
        page.text(x + off * 0.55 + 6, y + h - 13, num, "left", num_fs)

    def left(self, fy):      # point on the slanted left edge
        return (self.x + self.size * self.w * (1 - fy), self.y + fy * self.h)

    def right(self, fy):
        return (self.x + self.w - self.size * self.w * fy, self.y + fy * self.h)

    def top(self, fx):
        return (self.x + fx * self.w, self.y)

    def bottom(self, fx):
        return (self.x + fx * self.w, self.y + self.h)

    def e_left(self, fy):
        return (self.size * (1 - fy), fy)

    def e_right(self, fy):
        return (1 - self.size * fy, fy)


def arrow_in(page, box, fy, label, x0, fs=19):
    """External input from the left: label right-aligned at x0, arrow into the box's left edge."""
    px, py = box.left(fy)
    page.text(x0, py, label, "right", fs)
    sid = page.line([(x0 + 14, py), (px, py)], arrow=True)
    return sid


def arrow_out(page, box, fy, label, x1, fs=19):
    px, py = box.right(fy)
    page.line([(px, py), (x1, py)], arrow=True)
    page.text(x1 + 12, py, label, "left", fs)


def arrow_ctrl(page, box, fx, label, y0, fs=19):
    px, py = box.top(fx)
    page.line([(px, y0), (px, py)], arrow=True)
    page.text(px, y0 - 8 - 13 * (label.count("<br>") + 1), label, "center", fs)


def arrow_mech(page, box, fx, label, y1, fs=19):
    px, py = box.bottom(fx)
    page.line([(px, y1), (px, py)], arrow=True)
    page.text(px, y1 + 8 + 13 * (label.count("<br>") + 1), label, "center", fs)


def z_link(page, a, b, fy_a, fy_b, label, label_pos=None, align="left", fs=17, bend=None):
    """Template's connector between neighbouring modules: out of a's right edge, a slanted middle
    part, into b's left edge."""
    p0 = a.right(fy_a)
    p3 = b.left(fy_b)
    k = bend if bend is not None else 22
    p1 = (p0[0] + k, p0[1])
    p2 = (p3[0] - k, p3[1])
    page.line([p0, p1, p2, p3], arrow=True)
    if label:
        lx, ly = label_pos if label_pos else (p1[0] + 6, p0[1] - 16)
        page.text(lx, ly, label, align, fs)


def plane(page, x, y, w, h, num, size=0.132):
    style = (f"shape=parallelogram;perimeter=parallelogramPerimeter;fixedSize=0;size={size};html=1;"
             f"fillColor=none;strokeColor=#000000;strokeWidth={LW};")
    pid = page.cell(style, "", (x, y, w, h))
    off = size * w
    page.text(x + off * 0.25 + 30, y + h - 22, num, "left", 19)
    return (x, y, w, h, size)


def corners(x, y, w, h, size):
    off = size * w
    return {"tl": (x + off, y), "tr": (x + w, y), "bl": (x, y + h), "br": (x + w - off, y + h)}


def dash_corners(page, box, pl):
    """Dashed lines from the parent box's corners to the plane's corners."""
    bc = corners(box.x, box.y, box.w, box.h, box.size)
    pc = corners(*pl)
    for k in ("tl", "tr", "bl", "br"):
        page.line([bc[k], pc[k]], dashed=True, width=1)


def idef0_pages():
    pages = []

    # ---- A-0 context ----
    p = Page("a-0", "IDEF0 A-0 情境圖", 1760, 800)
    b = Box(p, 480, 280, 760, 250, "自動接垃圾", "A0", fs=30, num_fs=20)
    arrow_in(p, b, 0.22, "罐子的影像（兩台鏡頭）", 350)
    arrow_in(p, b, 0.44, "編碼器計數（四輪）", 350)
    arrow_in(p, b, 0.66, "電池電壓", 350)
    arrow_in(p, b, 0.88, "使用者操作（BOOT 鍵、手機）", 350)
    arrow_out(p, b, 0.35, "四輪 PWM", 1330)
    arrow_out(p, b, 0.70, "狀態顯示（LED、手機網頁）", 1330)
    arrow_ctrl(p, b, 0.24, "鏡頭內參<br>和安裝位置", 170)
    arrow_ctrl(p, b, 0.44, "顏色門檻<br>和曝光", 170)
    arrow_ctrl(p, b, 0.64, "運動參數<br>（加速度、PI、<br>電流上限）", 170)
    arrow_ctrl(p, b, 0.85, "停止條件<br>（9.9 V、堵轉、<br>鏡頭斷線）", 170)
    arrow_mech(p, b, 0.17, "XIAO ESP32S3<br>Sense ×2", 640)
    arrow_mech(p, b, 0.39, "ESP32-S3-<br>DevKitM-1", 640)
    arrow_mech(p, b, 0.61, "TB6612 ×2、<br>編碼器馬達 ×4", 640)
    arrow_mech(p, b, 0.83, "麥克納姆輪底盤、<br>3S 電池", 640)
    pages.append(p)

    # ---- function tree ----
    p = Page("tree", "IDEF0 功能階層", 1500, 560)
    rect = (f"rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#000000;strokeWidth={LW};"
            f"fontFamily={FONT};fontSize=19;fontColor=#000000;")
    root = p.cell(rect, "A0 自動接垃圾", (640, 30, 220, 50))
    mods = [("A1 偵測罐子位置<br>（兩台 XIAO）", ["A11 擷取影像", "A12 送影格脈衝", "A13 找罐子", "A14 送出觀測"]),
            ("A2 預測落點", ["A21 換算拍照時間", "A22 轉成射線", "A23 擬合拋物線", "A24 決定目標"]),
            ("A3 移動到落點", ["A31 規劃速度", "A32 換算四輪轉速", "A33 控制輪速", "A34 估計車子位置"]),
            ("A4 監測安全", ["電池電壓", "輪子堵轉", "鏡頭連線"]),
            ("A5 操作與顯示", ["BOOT 鍵", "手機網頁、序列埠", "LED、狀態頁"])]
    xs = [30, 330, 630, 930, 1210]
    for (lab, subs), x in zip(mods, xs):
        w = 250 if x < 1200 else 250
        mid = p.cell(rect, lab, (x, 150, w, 60))
        p.cell("html=1;rounded=0;endArrow=none;strokeColor=#000000;strokeWidth=1.3;edgeStyle=orthogonalEdgeStyle;"
               "exitX=0.5;exitY=1;exitDx=0;exitDy=0;entryX=0.5;entryY=0;entryDx=0;entryDy=0;",
               vertex=False, src=root, tgt=mid)
        for i, s in enumerate(subs):
            sy = 260 + i * 80
            dashed = not s.startswith("A")
            st = rect + ("dashed=1;dashPattern=5 4;" if dashed else "")
            p.cell(st, s, (x + 40, sy, w - 40, 50))
            p.line([(x + 18, 210 if i == 0 else sy - 55), (x + 18, sy + 25), (x + 40, sy + 25)])
    pages.append(p)

    # ---- A0 decomposition ----
    p = Page("a0", "IDEF0 A0 分解", 1960, 1300)
    top = Box(p, 700, 40, 520, 200, "自動接垃圾", "A0", fs=28, num_fs=19)
    arrow_in(p, top, 0.22, "罐子的影像", 580, fs=18)
    arrow_in(p, top, 0.44, "編碼器計數", 580, fs=18)
    arrow_in(p, top, 0.66, "電池電壓", 580, fs=18)
    arrow_in(p, top, 0.88, "使用者操作", 580, fs=18)
    arrow_out(p, top, 0.35, "四輪 PWM", 1330, fs=18)
    arrow_out(p, top, 0.70, "狀態顯示", 1330, fs=18)
    pl = plane(p, 110, 420, 1660, 820, "A0")
    dash_corners(p, top, pl)
    bw, bh = 300, 110
    a1 = Box(p, 330, 450, bw, bh, "偵測罐子位置", "A1")
    a2 = Box(p, 570, 600, bw, bh, "預測落點", "A2")
    a3 = Box(p, 810, 750, bw, bh, "移動到落點", "A3")
    a4 = Box(p, 1050, 900, bw, bh, "監測安全", "A4")
    a5 = Box(p, 1270, 1050, bw, bh, "操作與顯示", "A5")
    arrow_in(p, a1, 0.40, "罐子的影像", 140, fs=18)
    arrow_in(p, a3, 0.70, "編碼器計數", 140, fs=18)
    arrow_in(p, a4, 0.62, "電池電壓", 140, fs=18)
    arrow_in(p, a5, 0.60, "使用者操作", 140, fs=18)
    arrow_out(p, a3, 0.30, "四輪 PWM", 1800, fs=18)
    arrow_out(p, a5, 0.60, "狀態顯示", 1800, fs=18)
    z_link(p, a1, a2, 0.55, 0.40, "影格脈衝、BLOB 封包", (a1.right(0.55)[0] + 28, a1.right(0.55)[1] - 17), fs=17)
    z_link(p, a2, a3, 0.55, 0.40, "目標落點", (a2.right(0.55)[0] + 28, a2.right(0.55)[1] - 17), fs=17)
    z_link(p, a3, a4, 0.62, 0.35, "輪速", (a3.right(0.62)[0] + 28, a3.right(0.62)[1] - 17), fs=17)
    z_link(p, a4, a5, 0.55, 0.30, "停止原因", (a4.right(0.55)[0] + 28, a4.right(0.55)[1] - 17), fs=17)
    # feedback: car position from A3 back to A2 (an input, routed under A3 and into A2's left edge)
    s_ = a3.right(0.85)
    t = a2.left(0.80)
    yb = a3.y + a3.h + 25
    p.line([s_, (s_[0] + 26, s_[1]), (s_[0] + 26, yb), (t[0] - 60, yb), (t[0] - 60, t[1]), t], arrow=True)
    p.text(t[0] - 50, yb + 16, "車子位置（位置歷史）", "left", 17)
    # control: requests from A5 to A2 and A3, from above
    c2 = a2.top(0.62)
    c3 = a3.top(0.62)
    s5 = a5.right(0.25)
    ytop = 560
    p.line([s5, (s5[0] + 22, s5[1]), (s5[0] + 22, ytop), (c2[0], ytop), c2], arrow=True)
    p.line([(c3[0], ytop), c3], arrow=True)
    p.text(c3[0] + 40, ytop - 16, "操作要求（開始、待機、停止）", "left", 17)
    pages.append(p)

    # ---- A1, A2, A3 decompositions ----
    def decomp(pid, name, num, label, ins, outs, subs, links, ext_in, ext_out, extra=None):
        p = Page(pid, name, 1800, 1180)
        # parent box with an empty frame around it (the template's sub-level parent)
        fx, fy_, fw, fh = 600, 30, 640, 250
        p.cell(f"shape=parallelogram;perimeter=parallelogramPerimeter;fixedSize=0;size={SIZE};html=1;"
               f"fillColor=none;strokeColor=#000000;strokeWidth={LW};", "", (fx, fy_, fw, fh))
        top = Box(p, 680, 60, 470, 180, label, num, fs=26, num_fs=19)
        for fy, lab in ins:
            arrow_in(p, top, fy, lab, 520, fs=18)
        for fy, lab in outs:
            arrow_out(p, top, fy, lab, 1300, fs=18)
        pl = plane(p, 260, 440, 1340, 700, num)
        dash_corners(p, top, pl)
        boxes = []
        bw, bh = 300, 110
        for i, lab in enumerate(subs):
            x = 440 + i * 230
            y = 480 + i * 150
            boxes.append(Box(p, x, y, bw, bh, lab, f"{num}{i + 1}"))
        for i, (fa, fb, lab) in enumerate(links):
            a, b = boxes[i], boxes[i + 1]
            z_link(p, a, b, fa, fb, lab, (a.right(fa)[0] + 28, a.right(fa)[1] - 17), fs=17)
        for k, fy, lab in ext_in:
            arrow_in(p, boxes[k], fy, lab, 230, fs=18)
        for k, fy, lab in ext_out:
            arrow_out(p, boxes[k], fy, lab, 1690, fs=18)
        if extra:
            extra(p, boxes)
        return p

    pages.append(decomp(
        "a1", "IDEF0 A1 偵測罐子位置", "A1", "偵測罐子位置",
        [(0.40, "罐子的影像")], [(0.30, "影格脈衝"), (0.65, "BLOB 封包")],
        ["擷取影像", "送影格脈衝", "找罐子", "送出觀測"],
        [(0.55, 0.40, "240×176 影格"), (0.55, 0.40, "影格"), (0.55, 0.40, "質心 u、v，有沒有看到")],
        [(0, 0.45, "罐子的影像")], [(1, 0.20, "影格脈衝"), (3, 0.50, "BLOB 封包")]))

    pages.append(decomp(
        "a2", "IDEF0 A2 預測落點", "A2", "預測落點",
        [(0.30, "影格脈衝、BLOB 封包"), (0.70, "車子位置")], [(0.50, "目標落點")],
        ["換算拍照時間", "轉成射線", "擬合拋物線", "決定目標"],
        [(0.55, 0.40, "拍照時間、u、v"), (0.55, 0.40, "世界座標的射線"), (0.55, 0.40, "落點、落地時間")],
        [(0, 0.45, "影格脈衝、BLOB 封包"), (1, 0.75, "車子位置")], [(3, 0.50, "目標落點")]))

    pages.append(decomp(
        "a3", "IDEF0 A3 移動到落點", "A3", "移動到落點",
        [(0.30, "目標落點"), (0.70, "編碼器計數")], [(0.30, "四輪 PWM"), (0.55, "車子位置"), (0.80, "輪速")],
        ["規劃速度", "換算四輪轉速", "控制輪速", "估計車子位置"],
        [(0.55, 0.40, "車子的速度"), (0.55, 0.40, "四輪目標轉速"), (0.70, 0.40, "輪速")],
        [(0, 0.45, "目標落點"), (3, 0.70, "編碼器計數")],
        [(2, 0.30, "四輪 PWM"), (3, 0.40, "車子位置"), (2, 0.85, "輪速")]))
    return pages


# =====================================================================================
# GRAFCET
# =====================================================================================

SW = 50   # step size
STEP = (f"rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#000000;strokeWidth={LW};"
        f"fontFamily={FONT};fontSize=22;fontColor=#000000;")
ACT = (f"rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#000000;strokeWidth={LW};"
       f"fontFamily={FONT};fontSize=18;fontColor=#000000;spacingLeft=6;spacingRight=6;")
SUB = (f"shape=process;fixedSize=1;size=9;backgroundOutline=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;"
       f"strokeColor=#000000;strokeWidth={LW};fontFamily={FONT};fontSize=18;fontColor=#000000;")
HLINE = f"shape=line;html=1;strokeColor=#000000;strokeWidth={LW};"


class Chart:
    def __init__(self, page):
        self.p = page

    def step(self, num, cx, y, initial=False):
        p = self.p
        if initial:
            outer = p.cell(STEP, "", (cx - SW / 2, y, SW, SW))
            p.cell(STEP, str(num), (6, 6, SW - 12, SW - 12), parent=outer)
            return outer
        return p.cell(STEP, str(num), (cx - SW / 2, y, SW, SW))

    def action(self, step_id, cx, y, label, w, h=50, sub=False, x=None, link=True):
        p = self.p
        ax = x if x is not None else cx + SW / 2 + 40
        aid = p.cell(SUB if sub else ACT, label, (ax, y + (SW - h) / 2, w, h))
        if link:
            p.link(step_id, aid, (1, 0.5), (0, 0.5), arrow=False)
        return aid

    def trans(self, cx, y, cond, side="right", fs=19):
        p = self.p
        p.cell(HLINE, "", (cx - 14, y - 5, 28, 10))
        if side == "right":
            p.text(cx + 22, y, cond, "left", fs)
        else:
            p.text(cx - 22, y, cond, "right", fs)

    def down(self, a, b):
        self.p.link(a, b, (0.5, 1), (0.5, 0), arrow=False)

    def hline(self, x0, x1, y):
        return self.p.cell(HLINE, "", (x0, y - 5, x1 - x0, 10))

    def seg(self, pts, arrow=False):
        return self.p.line(pts, arrow=arrow)

    def goto(self, x, y, label):
        """Interrupted link: arrow down to (x, y + 26) with the destination step written beside it."""
        self.p.line([(x, y), (x, y + 26)], arrow=True)
        self.p.text(x, y + 42, label, "center", 17)


class G(Chart):
    """Helpers for laying out a chart column by column."""

    def act(self, sid, x, y, label, w, h=56, sub=False):
        return self.action(sid, x, y, label, w, h, sub=sub)

    def stack(self, sid, x, y, items, w, hh=40):
        """Several action boxes stacked to the right of a step, joined to its middle box."""
        p = self.p
        ax = x + SW / 2 + 40
        top = y + SW / 2 - hh * len(items) / 2
        ids = []
        for i, (label, sub) in enumerate(items):
            ids.append(p.cell(SUB if sub else ACT, label, (ax, top + i * hh, w, hh)))
        p.line([(x + SW / 2, y + SW / 2), (ax, y + SW / 2)])
        return ids

    def vlink(self, a, b):
        self.down(a, b)

    def orline(self, x0, x1, y):
        return self.hline(x0 - 12, x1 + 12, y)

    def comefrom(self, x, y, label, side="left", length=70):
        """Interrupted link coming in: a short arrow into the vertical link at (x, y)."""
        if side == "left":
            self.p.line([(x - length, y), (x, y)], arrow=True)
            self.p.text(x - length - 8, y, label, "right", 17)
        else:
            self.p.line([(x + length, y), (x, y)], arrow=True)
            self.p.text(x + length + 8, y, label, "left", 17)


def grafcet_pages():
    pages = []

    # ---------------- G0: main controller (A0) ----------------
    p = Page("g0", "GRAFCET G0 主控制器", 1520, 1400)
    c = G(p)
    X, XI, X6, XS = 330, 670, 790, 1110   # main column, idle stubs, step 6, stop stubs
    s0 = c.step(0, X, 40, initial=True)
    c.act(s0, X, 40, "開機：LED 白<br>showInit()", 210)
    s1 = c.step(1, X, 170)
    c.vlink(s0, s1)
    c.trans(X, 120, "after(X0, 1 s)")
    c.comefrom(X, 147, "從 2、5、7", "left")
    c.act(s1, X, 170, "待機：馬達停、可手動操作<br>enterIdle()、showIdle()", 290)
    # OR divergence under 1: start (center), home (step 6), stop
    y = 255
    c.orline(X, XS, y)
    c.seg([(X, 220), (X, y)])
    c.trans(X, 285, "startOk()")
    c.trans(X6, 285, "btnLong || reqHome")
    c.seg([(X6, y), (X6, 330)])
    c.trans(XS, 285, "stopAny()")
    c.seg([(XS, y), (XS, 300)])
    c.goto(XS, 300, "至 7")
    # step 6: homing from IDLE; stop on the left, back to 1 on the right
    s6 = c.step(6, X6, 330)
    c.act(s6, X6, 330, "回原位<br>driveHome()", 150)
    y6 = 410
    XS6 = X6 - 170
    c.orline(XS6, X6, y6)
    c.seg([(X6, 380), (X6, y6)])
    c.trans(X6, 440, "atHome() || reqIdle")
    c.seg([(X6, y6), (X6, 480), (1450, 480), (1450, 147), (X, 147)], arrow=True)
    c.trans(XS6, 440, "stopHoming(X6)", side="left")
    c.seg([(XS6, y6), (XS6, 455)])
    c.goto(XS6, 455, "至 7")
    # step 2: catching, with its two sub-GRAFCETs
    s2 = c.step(2, X, 600)
    c.seg([(X, y), (X, 600)])
    c.comefrom(X, 520, "從 7", "right", 60)
    c.stack(s2, X, 600, [("進入時設為原點  setHome()", False), ("Grafcet2 預測落點", True),
                         ("Grafcet3 移動到落點", True)], 270, 42)
    y2 = 720
    c.orline(X, XS, y2)
    c.seg([(X, 650), (X, y2)])
    c.trans(X, 750, "X24 && X32")
    c.trans(XI, 750, "idleReq()")
    c.seg([(XI, y2), (XI, 765)])
    c.goto(XI, 765, "至 1")
    c.trans(XS, 750, "stopCatching()")
    c.seg([(XS, y2), (XS, 765)])
    c.goto(XS, 765, "至 7")
    # step 4: judge
    s4 = c.step(4, X, 800)
    c.seg([(X, y2), (X, 800)])
    c.act(s4, X, 800, "判斷結果：LED 藍閃<br>showJudge()", 230)
    y4 = 880
    c.orline(X, XS, y4)
    c.seg([(X, 850), (X, y4)])
    c.trans(X, 910, "after(X4, 1.5 s)")
    c.trans(XS, 910, "stopAny()")
    c.seg([(XS, y4), (XS, 925)])
    c.goto(XS, 925, "至 7")
    # step 5: homing, then the next throw
    s5 = c.step(5, X, 960)
    c.seg([(X, y4), (X, 960)])
    c.act(s5, X, 960, "回原位<br>driveHome()", 150)
    y5 = 1040
    c.orline(X, XS, y5)
    c.seg([(X, 1010), (X, y5)])
    c.trans(X, 1070, "atHome()")
    c.seg([(X, y5), (X, 1100), (60, 1100), (60, 560), (X, 560)], arrow=True)
    c.trans(XI, 1070, "reqIdle")
    c.seg([(XI, y5), (XI, 1085)])
    c.goto(XI, 1085, "至 1")
    c.trans(XS, 1070, "stopHoming(X5)")
    c.seg([(XS, y5), (XS, 1085)])
    c.goto(XS, 1085, "至 7")
    # step 7: stop, reached from 1, 2, 4, 5, 6 (the links marked "至 7")
    X7 = 790
    c.seg([(X7, 1150), (X7, 1200)], arrow=True)
    p.text(X7 - 12, 1160, "從 1、2、4、5、6", "right", 17)
    s7 = c.step(7, X7, 1200)
    c.act(s7, X7, 1200, "停止：馬達停、LED 紅<br>reportStop()、motorsOff()", 270)
    y7 = 1280
    c.orline(X7, XS, y7)
    c.seg([(X7, 1250), (X7, y7)])
    c.trans(X7, 1310, "startOk()")
    c.seg([(X7, y7), (X7, 1325)])
    c.goto(X7, 1325, "至 2")
    c.trans(XS, 1310, "(btnLong || reqReset) && !batteryLow()")
    c.seg([(XS, y7), (XS, 1325)])
    c.goto(XS, 1325, "至 1")
    pages.append(p)

    # ---------------- Grafcet1 on each XIAO (A1) ----------------
    p = Page("g1", "GRAFCET G1 偵測罐子（XIAO）", 1150, 820)
    c = G(p)
    X, XR = 300, 660
    s10 = c.step(10, X, 40, initial=True)
    c.act(s10, X, 40, "初始化鏡頭、UART（setup()）<br>readCommands()", 290)
    s11 = c.step(11, X, 170)
    c.vlink(s10, s11)
    c.trans(X, 120, "camReady")
    c.act(s11, X, 170, "A11 擷取影像<br>readCommands()、a11Grab()", 260)
    y = 255
    c.orline(X, XR, y)
    c.seg([(X, 220), (X, y)])
    c.trans(X, 285, "frameReady()")
    c.trans(XR, 285, "!frameReady()")
    c.seg([(XR, y), (XR, 330)])
    s15 = c.step(15, XR, 330)
    c.act(s15, XR, 330, "記錄錯誤<br>noteGrabError()", 180)
    s12 = c.step(12, X, 330)
    c.seg([(X, y), (X, 330)])
    c.act(s12, X, 330, "A12 送影格脈衝<br>a12Pulse()", 200)
    s13 = c.step(13, X, 460)
    c.vlink(s12, s13)
    c.trans(X, 415, "=1")
    c.act(s13, X, 460, "A13 找罐子<br>a13FindCan()", 200)
    s14 = c.step(14, X, 590)
    c.vlink(s13, s14)
    c.trans(X, 545, "=1")
    c.act(s14, X, 590, "A14 送出 BLOB、每秒送狀態<br>a14Send()", 280)
    c.seg([(X, 640), (X, 700), (50, 700), (50, 147), (X, 147)], arrow=True)
    c.trans(X, 675, "=1")
    c.seg([(XR, 380), (XR, 440), (1080, 440), (1080, 147), (X, 147)], arrow=True)
    c.trans(XR, 410, "=1")
    pages.append(p)

    # ---------------- Grafcet2: landing point (A2) ----------------
    p = Page("g2", "GRAFCET G2 預測落點", 1150, 860)
    c = G(p)
    X, XR = 330, 700
    s20 = c.step(20, X, 60, initial=True)
    c.act(s20, X, 60, "等待丟擲", 130, 50)
    s21 = c.step(21, X, 190)
    c.vlink(s20, s21)
    c.trans(X, 140, "X2 && obsNew && obsQuiet")
    c.act(s21, X, 190, "新的一次丟擲、加入射線<br>startThrow()、a22AddRay()", 280)
    y = 275
    c.orline(X, XR, y)
    c.seg([(X, 240), (X, y)])
    c.trans(X, 305, "enoughRays()")
    c.trans(XR, 305, "throwOver()")
    c.seg([(XR, y), (XR, 490)])
    s22 = c.step(22, X, 345)
    c.seg([(X, y), (X, 345)])
    c.act(s22, X, 345, "加入射線、擬合、設定目標<br>a22AddRay()、a23Fit()", 290)
    c.seg([(X, 395), (X, 490)])
    c.trans(X, 445, "throwOver()")
    c.orline(X, XR, 490)
    s23 = c.step(23, X, 525)
    c.seg([(X, 490), (X, 525)])
    c.act(s23, X, 525, "記錄這次丟擲<br>recordThrow()", 200)
    y3 = 610
    c.orline(150, X, y3)
    c.seg([(X, 575), (X, y3)])
    c.trans(X, 640, "fitOk()")
    s24 = c.step(24, X, 680)
    c.seg([(X, y3), (X, 680)])
    c.act(s24, X, 680, "完成（G0 等這一步）", 210, 50)
    c.trans(150, 640, "!fitOk()", side="left")
    c.seg([(150, y3), (150, 665), (50, 665)], arrow=False)
    c.seg([(X, 730), (X, 800), (50, 800), (50, 25), (X, 25), (X, 60)], arrow=True)
    c.trans(X, 765, "!X2")
    pages.append(p)

    # ---------------- Grafcet3: move to the landing point (A3) ----------------
    p = Page("g3", "GRAFCET G3 移動到落點", 1150, 600)
    c = G(p)
    X, XR = 330, 720
    s30 = c.step(30, X, 60, initial=True)
    c.act(s30, X, 60, "等待目標", 130, 50)
    y = 145
    c.orline(X, XR, y)
    c.seg([(X, 110), (X, y)])
    c.trans(X, 175, "X2 && goalFresh")
    c.trans(XR, 175, "X24 && !goalFresh")
    c.seg([(XR, y), (XR, 360)])
    s31 = c.step(31, X, 215)
    c.seg([(X, y), (X, 215)])
    c.act(s31, X, 215, "開往目標，新目標直接換<br>moveToGoal()（A31～A34 在 1 kHz 迴圈）", 360)
    c.seg([(X, 265), (X, 360)])
    c.trans(X, 315, "X24 && (atGoal() || after(X31, 2 s))")
    c.orline(X, XR, 360)
    s32 = c.step(32, X, 395)
    c.seg([(X, 360), (X, 395)])
    c.act(s32, X, 395, "到達（G0 等這一步）", 210, 50)
    c.seg([(X, 445), (X, 520), (50, 520), (50, 25), (X, 25), (X, 60)], arrow=True)
    c.trans(X, 485, "!X2")
    pages.append(p)
    return pages


# =====================================================================================
# System architecture (hardware blocks and links)
# =====================================================================================

def block(page, x, y, w, h, label, fs=19):
    style = (f"rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#000000;strokeWidth={LW};"
             f"fontFamily={FONT};fontSize={fs};fontColor=#000000;")
    page.cell(style, label, (x, y, w, h))
    return (x, y, w, h)


def wire(page, pts, both=False, width=LW, dashed=False):
    style = ("html=1;rounded=0;endArrow=block;endFill=1;endSize=7;"
             + ("startArrow=block;startFill=1;startSize=7;" if both else "startArrow=none;")
             + f"strokeColor=#000000;strokeWidth={width};edgeStyle=none;"
             + ("dashed=1;dashPattern=6 4;" if dashed else ""))
    page.cell(style, vertex=False, sp=pts[0], tp=pts[-1], points=pts[1:-1])


def system_pages():
    """Hardware blocks: thin lines are signals, thick lines power, the dashed line Wi-Fi."""
    p = Page("system", "系統架構", 1760, 900)
    PW = 3.2   # power lines
    camA = block(p, 40, 110, 330, 120, "鏡頭 A<br>XIAO ESP32S3 Sense（OV3660）<br>Grafcet1：拍照、找罐子")
    camB = block(p, 40, 370, 330, 120, "鏡頭 B<br>XIAO ESP32S3 Sense（OV3660）<br>Grafcet1：拍照、找罐子")
    main = block(p, 600, 90, 420, 420, "主控<br>ESP32-S3-DevKitM-1<br><br>G0、Grafcet2、Grafcet3<br>"
                 "落點擬合<br>1 kHz 輪速 PID、里程計<br>BOOT 鍵、RGB LED")
    drvL = block(p, 1200, 110, 200, 100, "驅動板 L<br>TB6612")
    drvR = block(p, 1200, 390, 200, 100, "驅動板 R<br>TB6612")
    motL = block(p, 1500, 110, 230, 100, "馬達 FL、RL<br>JGA25-370＋編碼器")
    motR = block(p, 1500, 390, 230, 100, "馬達 FR、RR<br>JGA25-370＋編碼器")
    phone = block(p, 600, 690, 420, 100, "手機、筆電<br>網頁、指令、序列埠輸出、OTA")
    bank = block(p, 40, 690, 330, 100, "行動電源 5 V")
    batt = block(p, 1200, 690, 530, 100, "18650 ×3 串聯（11.1 V）<br>保險絲 7.5 A、開關")

    # cameras to the main board: UART both ways, frame pulse one way
    for (x, y, w, h) in (camA, camB):
        wire(p, [(x + w, y + 40), (600, y + 40)], both=True)
        p.text(485, y + 22, "UART：BLOB 封包、設定", "center", 17)
        wire(p, [(x + w, y + 88), (600, y + 88)])
        p.text(485, y + 70, "影格脈衝", "center", 17)
    # main board to the drivers (PWM), drivers to the motors
    for (x, y, w, h), (mx, my, mw, mh) in ((drvL, motL), (drvR, motR)):
        wire(p, [(1020, y + 35), (x, y + 35)])
        p.text(1110, y + 17, "PWM ×4", "center", 17)
        wire(p, [(x + w, y + h / 2), (mx, my + mh / 2)], width=PW)
    # encoders back to the main board, both over the top so they cross no power line
    wire(p, [(1615, 110), (1615, 50), (990, 50), (990, 90)])
    p.text(1300, 68, "編碼器（FL、RL）", "center", 17)
    wire(p, [(1730, 440), (1750, 440), (1750, 20), (960, 20), (960, 90)])
    p.text(1300, 4, "編碼器（FR、RR）", "center", 17)
    # Wi-Fi
    wire(p, [(810, 690), (810, 510)], both=True, dashed=True)
    p.text(826, 600, "Wi-Fi", "left", 17)
    # power: battery to both drivers' VM, a divider to the ADC; power bank to the three boards
    wire(p, [(1300, 690), (1300, 490)], width=PW)
    wire(p, [(1300, 600), (1170, 600), (1170, 180), (1200, 180)], width=PW)
    p.text(1316, 645, "VM", "left", 17)
    wire(p, [(1200, 760), (1100, 760), (1100, 470), (1020, 470)])
    p.text(1088, 640, "分壓 1/6<br>→ ADC", "right", 17)
    wire(p, [(370, 740), (540, 740), (540, 490), (600, 490)], width=PW)
    wire(p, [(205, 690), (205, 490)], width=PW)
    wire(p, [(160, 690), (160, 600), (20, 600), (20, 170), (40, 170)], width=PW)
    p.text(556, 620, "5 V", "left", 17)
    return [p]


if __name__ == "__main__":
    write(os.path.join(ROOT, "diagrams", "idef0.drawio"), idef0_pages())
    write(os.path.join(ROOT, "diagrams", "grafcet.drawio"), grafcet_pages())
    write(os.path.join(ROOT, "diagrams", "system.drawio"), system_pages())
    print("wrote diagrams/idef0.drawio, diagrams/grafcet.drawio, diagrams/system.drawio")
