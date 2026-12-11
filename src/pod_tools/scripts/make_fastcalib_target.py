#!/usr/bin/env python3
"""Generate the FAST-Calib LiDAR-camera target (hku-mars/FAST-Calib, README technical drawing):

  board 1400 x 1000 mm, 4 circular HOLES dia 240 mm, centres on a 500 x 400 mm rectangle
  centred on the board; 4 ArUco markers DICT_6X6_250, 200 mm, 50 mm in from the corners:
  ID 1 top-left, ID 2 top-right, ID 3 bottom-left, ID 4 bottom-right (FAST-Calib qr_detect.hpp
  boardIds {1,2,4,3} for TL, TR, BR, BL).

Outputs (vector, exact mm):
  fastcalib_board_1400x1000_1to1.pdf   full board at 1:1 (large-format print): markers, hole cut
                                       lines with centre crosses, outline
  fastcalib_markers_A3.pdf             one 200 mm marker per A3 page (to glue on a cut board)
  fastcalib_board_cut.svg              outline + 4 holes only (laser cutter / CNC), mm units

Needs pyx (PYTHONPATH) and OpenCV with aruco.
  make_fastcalib_target.py <out_dir>
"""
import os
import sys

import cv2
from pyx import canvas, color, document, path, style, text, unit

W, H = 1400.0, 1000.0          # mm
MARKER = 200.0
EDGE = 50.0
HOLE_D = 240.0
HOLES_DX, HOLES_DY = 500.0, 400.0
IDS = {"TL": 1, "TR": 2, "BL": 3, "BR": 4}

unit.set(defaultunit="mm")
text.set(text.LatexRunner)


def marker_bits(mid):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
    return cv2.aruco.generateImageMarker(d, mid, 8)  # 8x8 cells incl. 1-cell black border


def draw_marker(c, x0, y0, size, mid):
    """x0, y0 = bottom-left corner (pyx y up)."""
    bits = marker_bits(mid)
    cell = size / 8.0
    c.fill(path.rect(x0, y0, size, size), [color.rgb.white])
    for r in range(8):
        for k in range(8):
            if bits[r, k] < 128:
                # image row 0 is the top
                c.fill(path.rect(x0 + k * cell, y0 + (7 - r) * cell, cell * 1.001, cell * 1.001),
                       [color.rgb.black])


def hole_centres():
    cx, cy = W / 2, H / 2
    return [(cx + sx * HOLES_DX / 2, cy + sy * HOLES_DY / 2) for sx in (-1, 1) for sy in (-1, 1)]


def marker_corners():
    return {"TL": (EDGE, H - EDGE - MARKER), "TR": (W - EDGE - MARKER, H - EDGE - MARKER),
            "BL": (EDGE, EDGE), "BR": (W - EDGE - MARKER, EDGE)}


def board_pdf(out):
    c = canvas.canvas()
    c.stroke(path.rect(0, 0, W, H), [style.linewidth(1.0)])
    for k, (x, y) in marker_corners().items():
        draw_marker(c, x, y, MARKER, IDS[k])
        c.text(x, y - 12, f"ArUco 6x6\\_250 id {IDS[k]}, {MARKER:.0f} mm", [text.size.Large])
    for (x, y) in hole_centres():
        c.stroke(path.circle(x, y, HOLE_D / 2), [style.linewidth(1.0), color.rgb.red])
        c.stroke(path.line(x - 10, y, x + 10, y), [color.rgb.red])
        c.stroke(path.line(x, y - 10, x, y + 10), [color.rgb.red])
    c.text(W / 2 - 330, H / 2 - 6,
           "FAST-Calib target 1400 x 1000 mm. Red circles: CUT OUT (dia 240 mm). Print at 100 \\%.",
           [text.size.Large])
    # 100 mm check bar
    c.stroke(path.line(W / 2 - 50, 20, W / 2 + 50, 20), [style.linewidth(2.0)])
    c.text(W / 2 - 45, 26, "check: this bar is 100 mm", [text.size.normalsize])
    document.document([document.page(c, paperformat=document.paperformat(W, H, name="board"),
                                     fittosize=0, centered=0, margin=0)]).writePDFfile(out)


def markers_a3(out):
    pages = []
    a3 = document.paperformat.A3
    for name in ("TL", "TR", "BL", "BR"):
        c = canvas.canvas()
        x0, y0 = (297 - MARKER) / 2, (420 - MARKER) / 2
        draw_marker(c, x0, y0, MARKER, IDS[name])
        c.text(x0, y0 - 15, f"FAST-Calib ArUco DICT\\_6X6\\_250 id {IDS[name]} -- position: {name} "
               f"(TL=top-left ... seen from the front)", [text.size.normalsize])
        c.text(x0, y0 - 25, f"Black square must measure exactly {MARKER:.0f} mm. Print at 100 \\%, no scaling.",
               [text.size.normalsize])
        c.stroke(path.line(x0, y0 + MARKER + 15, x0 + 100, y0 + MARKER + 15), [style.linewidth(1.0)])
        c.text(x0 + 105, y0 + MARKER + 13, "100 mm", [text.size.small])
        pages.append(document.page(c, paperformat=a3, fittosize=0, centered=0, margin=0))
    document.document(pages).writePDFfile(out)


def cut_svg(out):
    els = [f'<rect x="0" y="0" width="{W}" height="{H}" fill="none" stroke="black" stroke-width="0.2"/>']
    for (x, y) in hole_centres():
        els.append(f'<circle cx="{x}" cy="{H - y}" r="{HOLE_D / 2}" fill="none" stroke="red" stroke-width="0.2"/>')
    for k, (x, y) in marker_corners().items():  # engrave/mark marker outlines (blue = score only)
        els.append(f'<rect x="{x}" y="{H - y - MARKER}" width="{MARKER}" height="{MARKER}" '
                   f'fill="none" stroke="blue" stroke-width="0.2"/>')
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" '
           f'viewBox="0 0 {W} {H}">\n<!-- red: cut holes, black: board outline, blue: marker '
           f'placement (score/mark only) -->\n' + "\n".join(els) + "\n</svg>\n")
    open(out, "w").write(svg)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "."
    os.makedirs(out, exist_ok=True)
    board_pdf(os.path.join(out, "fastcalib_board_1400x1000_1to1.pdf"))
    markers_a3(os.path.join(out, "fastcalib_markers_A3.pdf"))
    cut_svg(os.path.join(out, "fastcalib_board_cut.svg"))
    print("wrote", out)


if __name__ == "__main__":
    main()
