"""Print-ready checkerboards for calibrating the two XIAO cameras (design doc 3.3, 5.1).

9 x 6 squares, so OpenCV sees 8 x 5 inner corners (one even, one odd: the board's orientation
is unambiguous). At 240x176 the focal length is about 131.5 px, so a 40 mm square is about 10 px
at 50 cm and 5 px at 1 m; corners need roughly 8 px or more, so calibrate at 30-60 cm.

Writes calibration/checkerboard_A3_40mm.pdf (main) and checkerboard_A4_28mm.pdf (if only A4
printing is available). Print at actual size (100 %, no "fit to page") and check the 100 mm bar.

    uv run --no-project --with reportlab python tools/make_checkerboard.py
"""

from pathlib import Path

from reportlab.lib.pagesizes import A3, A4, landscape
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

COLS, ROWS = 9, 6
OUT = Path(__file__).resolve().parent.parent / "calibration"


def board(path, page, square_mm):
    w, h = landscape(page)
    s = square_mm * mm
    x0 = (w - COLS * s) / 2
    y0 = (h - ROWS * s) / 2 + 4 * mm  # room for the scale bar below
    c = canvas.Canvas(str(path), pagesize=(w, h))
    c.setAuthor("陳彥璋")
    c.setCreator("")
    c.setProducer("")
    c.setTitle(f"Checkerboard {COLS}x{ROWS}, {square_mm:g} mm")
    for r in range(ROWS):
        for col in range(COLS):
            if (r + col) % 2 == 0:
                c.rect(x0 + col * s, y0 + r * s, s, s, stroke=0, fill=1)
    # 100 mm scale bar and label, under the board, clear of its white border
    by = y0 - 0.75 * s
    c.setLineWidth(0.6)
    c.line(x0, by, x0 + 100 * mm, by)
    for x in (x0, x0 + 100 * mm):
        c.line(x, by - 2 * mm, x, by + 2 * mm)
    c.setFont("Helvetica", 8)
    c.drawString(x0 + 104 * mm, by - 1 * mm,
                 f"100 mm  |  {COLS} x {ROWS} squares ({COLS - 1} x {ROWS - 1} inner corners), "
                 f"{square_mm:g} mm each  |  print at 100 %")
    c.showPage()
    c.save()


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    board(OUT / "checkerboard_A3_40mm.pdf", A3, 40)
    board(OUT / "checkerboard_A4_28mm.pdf", A4, 28)
