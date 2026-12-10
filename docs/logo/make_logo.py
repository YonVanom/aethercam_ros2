"""The AEtherCam logo as SVG files: a camera lens at the centre of the aether symbol (Torbern
Bergman, ca. 1775), and the word mark. The word mark is Noto Sans ExtraBold (SIL Open Font
License), turned into outlines. Run: python3 docs/logo/make_logo.py [folder]"""
import math
import os
import sys

from fontTools.pens.svgPathPen import SVGPathPen
from fontTools.pens.transformPen import TransformPen
from fontTools.ttLib import TTFont

FONT = "/usr/share/fonts/truetype/noto/NotoSans-ExtraBold.ttf"
NAVY, TEAL, WHITE = "#16263a", "#159aa8", "#ffffff"
# colour schemes: (circles, barrel and "AEther"; glass and "Cam"; lens centre)
SCHEMES = {"light": (NAVY, TEAL, NAVY),             # for light backgrounds
           "dark": ("#e6edf3", "#3cc4d2", "#11161c"),  # for dark backgrounds
           "any": ("#5b7ea6", "#1fa6b4", NAVY)}     # readable on light and dark: the README on GitHub


def text_path(text, size):
    """Outlines of text at the origin (baseline y = 0); returns (svg path d, advance width)."""
    f = TTFont(FONT)
    gs, cmap, hmtx = f.getGlyphSet(), f.getBestCmap(), f["hmtx"]
    sc = size / f["head"].unitsPerEm
    d, x = [], 0.0
    for ch in text:
        g = cmap[ord(ch)]
        pen = SVGPathPen(gs)
        gs[g].draw(TransformPen(pen, (sc, 0, 0, -sc, x, 0)))
        d.append(pen.getCommands())
        x += hmtx[g][0] * sc
    return " ".join(d), x


def ring(cx, cy, r, w, c):
    return '<circle cx="%g" cy="%g" r="%g" fill="none" stroke="%s" stroke-width="%g"/>' % (cx, cy, r, c, w)


def disc(cx, cy, r, c):
    return '<circle cx="%g" cy="%g" r="%g" fill="%s"/>' % (cx, cy, r, c)


def lens(cx, cy, r, ink, glass, centre, mono=False):
    """Barrel, glass with a reflection, centre. mono: the glass is left open (transparent)."""
    w = r * .22
    g = r - w
    s = ring(cx, cy, r - w / 2, w, ink)
    if not mono:
        rr = g * .68
        p = lambda a: (cx + rr * math.cos(math.radians(a)), cy + rr * math.sin(math.radians(a)))
        (x0, y0), (x1, y1) = p(200), p(250)
        s += disc(cx, cy, g + .5, glass)
        s += ('<path d="M %.2f %.2f A %g %g 0 0 1 %.2f %.2f" fill="none" stroke="%s" stroke-width="%g" stroke-linecap="round"/>'
              % (x0, y0, rr, rr, x1, y1, WHITE, g * .13))
    return s + disc(cx, cy, r * .3, centre)


def mark(ink, glass, centre, small=False, mono=False):
    """The mark in a 210 x 210 box: the lens at the centre of the aether symbol's three circles."""
    cx, cy = 105, 112
    R, D, rs, sw = (66, 82, 14, 12) if small else (60, 84, 12, 9)
    sat = [(cx, cy - D), (cx - D * .866, cy + D * .5), (cx + D * .866, cy + D * .5)]
    return "".join(ring(x, y, rs, sw, ink) for x, y in sat) + lens(cx, cy, R, ink, glass, centre, mono)


def svg(body, w, h):
    return '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %g %g" width="%g" height="%g">%s</svg>\n' % (w, h, round(w, 1), h, body)


def logo(scheme):
    ink, glass, centre = SCHEMES[scheme]
    ae_d, w1 = text_path("AEther", 100)
    cam_d, w2 = text_path("Cam", 100)
    x0 = 248
    body = mark(ink, glass, centre)
    body += '<g transform="translate(%g 140)"><path d="%s" fill="%s"/></g>' % (x0, ae_d, ink)
    body += '<g transform="translate(%g 140)"><path d="%s" fill="%s"/></g>' % (x0 + w1, cam_d, glass)
    return svg(body, x0 + w1 + w2 + 12, 210)


out = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__))
files = {
    "logo.svg": logo("light"),
    "logo-dark.svg": logo("dark"),
    "logo-any.svg": logo("any"),
    "mark.svg": svg(mark(*SCHEMES["light"]), 210, 210),
    "mark-dark.svg": svg(mark(*SCHEMES["dark"]), 210, 210),
    "mark-any.svg": svg(mark(*SCHEMES["any"]), 210, 210),
    "mark-small.svg": svg(mark(*SCHEMES["light"], small=True), 210, 210),           # 16 to 32 px
    "mark-mono.svg": svg(mark(NAVY, None, NAVY, mono=True), 210, 210),
    "mark-mono-white.svg": svg(mark(WHITE, None, WHITE, mono=True), 210, 210),
}
for name, text in files.items():
    with open(os.path.join(out, name), "w") as f:
        f.write(text)
print("wrote %d files to %s" % (len(files), out))
