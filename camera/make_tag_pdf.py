"""Writes a print-ready US Letter PDF of the official tag36h11 id 0 (vector, exact size).

    .venv/Scripts/python make_tag_pdf.py            # tags/tag36h11_id0_160mm_letter.pdf

Print at "Actual size" / 100 %, NOT "Fit to page". Then measure the black square.
"""
import argparse
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MM = 72 / 25.4
PW, PH = 215.9, 279.4  # US Letter, mm


def cells():
    """10x10 grid, True = black (outer ring is the white border)."""
    img = cv2.imread(os.path.join(HERE, "tags", "tag36_11_00000.png"), cv2.IMREAD_UNCHANGED)
    g = img[..., :3].mean(axis=2)
    if img.shape[2] == 4:
        g = np.where(img[..., 3] > 0, g, 255)
    return g < 128


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--size", type=float, default=160.0, help="black-square edge, mm")
    a = ap.parse_args()
    c = a.size / 8
    x0, y0 = PW / 2 - a.size / 2, PH / 2 - a.size / 2  # black square centred on the page
    if x0 < c:
        ap.error("too big: a white border of at least 1 cell (size/8) must fit on the page")
    ops = ["0 g"]
    black = cells()[1:9, 1:9]
    # One path for all cells, so no hairline gaps show between neighbouring black cells.
    for r in range(8):
        k = 0
        while k < 8:
            n = k
            while n < 8 and black[r, n]:
                n += 1
            if n > k:
                ops.append("%.4f %.4f %.4f %.4f re" % (
                    (x0 + k * c) * MM, (y0 + (7 - r) * c - (0.02 if r < 7 and black[r + 1, k:n].any() else 0)) * MM,
                    (n - k) * c * MM, (c + (0.02 if r < 7 and black[r + 1, k:n].any() else 0)) * MM))
            k = max(n, k + 1)
    ops.append("f")

    def text(x, y, size, s):
        ops.append("BT /F1 %g Tf %.2f %.2f Td (%s) Tj ET" % (size, x * MM, y * MM, s))

    # Labels sit outside the 1-cell white border the detector needs.
    ops.append("0.45 g 0.45 G 0.6 w")
    top = y0 + a.size + c + 6
    text(PW / 2 - 23, top, 11, "TOP of tag  =  drone nose, +Y")
    bot = y0 - c - 8
    ops.append("%.3f %.3f m %.3f %.3f l S" % ((PW / 2 - 50) * MM, bot * MM, (PW / 2 + 50) * MM, bot * MM))
    for x in (-50, 50):
        ops.append("%.3f %.3f m %.3f %.3f l S" % ((PW / 2 + x) * MM, (bot - 2) * MM, (PW / 2 + x) * MM, (bot + 2) * MM))
    text(PW / 2 - 50, bot - 7, 9, "This line must measure 100 mm. Print at 100% / Actual size.")
    text(PW / 2 - 50, bot - 12, 9, "tag36h11  id 0  black square %g mm = %.2f in" % (a.size, a.size / 25.4))

    stream = "\n".join(ops).encode()
    objs = [b"<< /Type /Catalog /Pages 2 0 R /ViewerPreferences << /PrintScaling /None >> >>",
            b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
            b"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 612 792] /Contents 4 0 R "
            b"/Resources << /Font << /F1 5 0 R >> >> >>",
            b"<< /Length %d >>\nstream\n" % len(stream) + stream + b"\nendstream",
            b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>"]
    out = b"%PDF-1.4\n"
    off = []
    for i, o in enumerate(objs, 1):
        off.append(len(out))
        out += b"%d 0 obj\n" % i + o + b"\nendobj\n"
    xref = len(out)
    out += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objs) + 1)
    out += b"".join(b"%010d 00000 n \n" % o for o in off)
    out += b"trailer << /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objs) + 1, xref)
    path = os.path.join(HERE, "tags", "tag36h11_id0_%gmm_letter.pdf" % a.size)
    with open(path, "wb") as f:
        f.write(out)
    print("wrote", path)


if __name__ == "__main__":
    main()
