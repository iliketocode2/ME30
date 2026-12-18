"""
KiCad-style redraw of load_cell_lm358_amplifier_schematic_final.png.

    python make_loadcell_amp_schematic.py   ->  loadcell_amp_schematic.png / .pdf

Nets (same as the original drawing):
    +12V : supply +, load cell E+ (red), LM358 pin 8
    GND  : supply -, load cell E- (black), LM358 pin 4, pot end, D1 anode, KB2040 GND
    A-   : load cell A- (white) -> Rs 1k -> pin 2 (-)
    A+   : load cell A+ (green) -> Rs 1k -> pin 3 (+)
    pin 2 <-> pin 1 : Rbig 300k                     (feedback)
    pin 3 <-> Vref  : Rbig 300k
    Vref : U1B pin 7 (out), tied to pin 6 (-)        (buffer)
    U1B pin 5 (+) : 10k pot wiper, pot between +3V3 (KB2040 3V3) and GND
    pin 1 -> 1k -> A0 node: D1 3.3 V Zener (cathode) to GND, KB2040 A0
    (simplified build: no capacitors)
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))

W, H = 297, 210                       # A4 landscape, mm, y grows downward
WIRE, BODY, FILL = "#008400", "#840000", "#FFFFC2"
PNUM, PNAME, REFC, TXT, PWR = "#A90000", "#006464", "#006464", "#222222", "#840000"

fig = plt.figure(figsize=(29.7 / 1.6, 21.0 / 1.6), dpi=200)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(H, 0)
ax.set_aspect("equal")
ax.axis("off")
fig.patch.set_facecolor("#F5F4EF")


# ------------------------------------------------------------------ primitives
def line(pts, color=WIRE, lw=1.3, z=3, ls="-"):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, ls=ls, solid_capstyle="round", zorder=z)


def dot(x, y):
    ax.add_patch(Circle((x, y), 0.75, color=WIRE, zorder=6))


def text(x, y, s, size=8, color=TXT, ha="left", va="center", weight="normal", style="normal", z=7):
    ax.text(x, y, s, fontsize=size, color=color, ha=ha, va=va, fontweight=weight,
            fontstyle=style, zorder=z, family="DejaVu Sans")


def labels(x, y, ref, value, ha="left"):
    text(x, y - 1.8, ref, 7.5, REFC, ha)
    text(x, y + 1.8, value, 7.5, REFC, ha)


def vres(x, y1, y2, ref, value, side="R"):
    c, h = (y1 + y2) / 2, 3.8
    line([(x, y1), (x, c - h)], BODY, 1.2)
    line([(x, c + h), (x, y2)], BODY, 1.2)
    ax.add_patch(Rectangle((x - 1.3, c - h), 2.6, 2 * h, fc="none", ec=BODY, lw=1.3, zorder=4))
    if side == "R":
        labels(x + 2.6, c, ref, value)
    else:
        labels(x - 2.6, c, ref, value, "right")


def hres(x1, x2, y, ref, value):
    c, h = (x1 + x2) / 2, 3.8
    line([(x1, y), (c - h, y)], BODY, 1.2)
    line([(c + h, y), (x2, y)], BODY, 1.2)
    ax.add_patch(Rectangle((c - h, y - 1.3), 2 * h, 2.6, fc="none", ec=BODY, lw=1.3, zorder=4))
    text(c, y - 3.0, f"{ref}  {value}", 7.5, REFC, "center", "bottom")


def vcap(x, y1, y2, ref, value, side="R"):
    c, g = (y1 + y2) / 2, 0.75
    line([(x, y1), (x, c - g)], BODY, 1.2)
    line([(x, c + g), (x, y2)], BODY, 1.2)
    for yy in (c - g, c + g):
        line([(x - 2.2, yy), (x + 2.2, yy)], BODY, 1.6)
    if side == "R":
        labels(x + 3.2, c, ref, value)
    else:
        labels(x - 3.2, c, ref, value, "right")


def hcap(x1, x2, y, ref, value):
    c, g = (x1 + x2) / 2, 0.75
    line([(x1, y), (c - g, y)], BODY, 1.2)
    line([(c + g, y), (x2, y)], BODY, 1.2)
    for xx in (c - g, c + g):
        line([(xx, y - 2.2), (xx, y + 2.2)], BODY, 1.6)
    text(c, y - 3.0, f"{ref}  {value}", 7.5, REFC, "center", "bottom")


def zener(x, y1, y2, ref, value):
    """Vertical Zener, cathode at the top (y1)."""
    c = (y1 + y2) / 2
    line([(x, y1), (x, c - 1.6)], BODY, 1.2)
    line([(x, c + 1.6), (x, y2)], BODY, 1.2)
    ax.add_patch(Polygon([(x - 1.9, c + 1.6), (x + 1.9, c + 1.6), (x, c - 1.6)],
                         closed=True, fc="none", ec=BODY, lw=1.3, zorder=4))
    line([(x - 1.9, c - 1.6), (x + 1.9, c - 1.6)], BODY, 1.4)
    line([(x - 1.9, c - 1.6), (x - 2.6, c - 0.8)], BODY, 1.4)
    line([(x + 1.9, c - 1.6), (x + 2.6, c - 2.4)], BODY, 1.4)
    labels(x - 3.4, c, ref, value, "right")


def gnd(x, y):
    line([(x, y), (x, y + 2.0)], PWR, 1.2)
    ax.add_patch(Polygon([(x - 2.0, y + 2.0), (x + 2.0, y + 2.0), (x, y + 4.2)],
                         closed=True, fc="none", ec=PWR, lw=1.2, zorder=4))
    text(x, y + 6.0, "GND", 6.5, PNAME, "center")


def vplus(x, y, name):
    line([(x, y), (x, y - 2.5)], PWR, 1.2)
    line([(x - 1.6, y - 2.5), (x, y - 4.0), (x + 1.6, y - 2.5)], PWR, 1.2)
    text(x, y - 5.2, name, 7, PNAME, "center", "bottom")


def opamp(tip_x, cy, base_x, half, pins, ref, value, label_xy):
    """Triangle from base (x=base_x, cy+-half) to tip (tip_x, cy).
    pins: list of (x1,y1,x2,y2,num,num_xy)."""
    ax.add_patch(Polygon([(base_x, cy - half), (base_x, cy + half), (tip_x, cy)],
                         closed=True, fc=FILL, ec=BODY, lw=1.4, zorder=2))
    for x1, y1, x2, y2, num, (nx, ny) in pins:
        line([(x1, y1), (x2, y2)], BODY, 1.2)
        text(nx, ny, num, 6.5, PNUM, "center")
    s = 1 if tip_x > base_x else -1
    text(base_x + s * 1.6, cy - half / 2, "−", 9, BODY, "center", weight="bold")
    text(base_x + s * 1.6, cy + half / 2, "+", 9, BODY, "center", weight="bold")
    text(*label_xy, ref, 7.5, REFC, "center")
    text(label_xy[0], label_xy[1] + 3.4, value, 7.5, REFC, "center", weight="bold")


# ------------------------------------------------------------------ sheet frame
ax.add_patch(Rectangle((3, 3), W - 6, H - 6, fc="none", ec=BODY, lw=1.2))
ax.add_patch(Rectangle((6, 6), W - 12, H - 12, fc="none", ec=BODY, lw=0.9))
for i in range(6):
    x0 = 6 + (W - 12) * i / 6
    if i:
        line([(x0, 3), (x0, 6)], BODY, 0.9)
        line([(x0, H - 6), (x0, H - 3)], BODY, 0.9)
    for yy in (4.5, H - 4.5):
        text(x0 + (W - 12) / 12, yy, str(i + 1), 6, BODY, "center")
for i in range(4):
    y0 = 6 + (H - 12) * i / 4
    if i:
        line([(3, y0), (6, y0)], BODY, 0.9)
        line([(W - 6, y0), (W - 3, y0)], BODY, 0.9)
    for xx in (4.5, W - 4.5):
        text(xx, y0 + (H - 12) / 8, "ABCD"[i], 6, BODY, "center")

# ------------------------------------------------------------------ load cell bridge
XL, XR, XC = 30, 56, 43           # left leg, right leg, centre
Y_TOP, Y_A, Y_BOT = 54, 87, 120   # top bar, A+/A- nodes, bottom bar
ax.add_patch(Rectangle((16, 46), 60, 82, fc="#EFEFEF", ec="#888888", lw=1.0, ls="--", zorder=1))
text(18, 124.5, "LC1  Load cell", 7.5, REFC, "left", weight="bold")

line([(XL, Y_TOP), (XR, Y_TOP)])
line([(XC, Y_TOP), (XC, 40)])
dot(XC, Y_TOP)
vplus(XC, 40, "+12V")
text(XC + 1.5, 44, "E+ (red)", 6.5, "#B00000")

vres(XL, Y_TOP, Y_A, "", "R−Δ")
vres(XL, Y_A, Y_BOT, "", "R+Δ")
vres(XR, Y_TOP, Y_A, "", "R+Δ")
vres(XR, Y_A, Y_BOT, "", "R−Δ")

line([(XL, Y_BOT), (XR, Y_BOT)])
line([(XC, Y_BOT), (XC, 132)])
dot(XC, Y_BOT)
gnd(XC, 132)
text(XC + 1.5, 129.5, "E− (black)", 6.5, "#333333")

dot(XL, Y_A)
dot(XR, Y_A)
text(XL - 2.0, Y_A - 1.4, "A+", 7, PNAME, "right", "bottom", weight="bold")
text(XR + 2.0, Y_A - 1.4, "A−", 7, PNAME, "left", "bottom", weight="bold")
text(77.5, Y_A - 1.2, "A− (white)", 6.5, "#555555", "left", "bottom")
text(15, 146.8, "A+ (green)", 6.5, "#1B7A3A", "left", "bottom")

# ------------------------------------------------------------------ U1A input stage
Y_N, Y_P = 87, 97                 # pin 2 (-) and pin 3 (+) levels
XJ = 120                          # input junction column
RS1, RS2 = 86, 110                # Rs span

# A- -> Rs -> pin 2
line([(XR, Y_N), (RS1, Y_N)])
hres(RS1, RS2, Y_N, "R1", "Rs 1k")
line([(RS2, Y_N), (135, Y_N)])
dot(XJ, Y_N)

# A+ -> around the cell -> Rs -> pin 3
line([(XL, Y_A), (11, Y_A), (11, 148), (RS1, 148), (RS1, Y_P)])
hres(RS1, RS2, Y_P, "R2", "Rs 1k")
line([(RS2, Y_P), (135, Y_P)])
dot(XJ, Y_P)

# feedback Rbig from pin 2 to pin 1
XO = 172
line([(XJ, Y_N), (XJ, 64)])
line([(XO, 64), (XO, 92)])
hres(XJ, XO, 64, "R3", "Rbig 300k")

# Rbig from pin 3 to Vref
vres(XJ, Y_P, 124, "R4", "Rbig 300k")
line([(XJ, 124), (XJ, 140), (140, 140)])
text(122, 138.6, "Vref", 7.5, "#005000", "left", "bottom", weight="bold")

# U1A
opamp(160, 92, 140, 10, [
    (135, Y_N, 140, Y_N, "2", (137.5, Y_N - 1.6)),
    (135, Y_P, 140, Y_P, "3", (137.5, Y_P - 1.6)),
    (160, 92, 165, 92, "1", (162.5, 90.4)),
    (150, 87, 150, 80, "8", (151.6, 83.5)),
    (150, 97, 150, 104, "4", (151.6, 100.5)),
], "U1A", "LM358", (157, 79))
line([(165, 92), (XO, 92)])
vplus(150, 80, "+12V")
gnd(150, 104)

# ------------------------------------------------------------------ U1B Vref buffer
opamp(146, 140, 162, 7, [
    (162, 137, 167, 137, "6", (164.5, 135.4)),
    (162, 143, 167, 143, "5", (164.5, 141.4)),
    (146, 140, 140, 140, "7", (143, 138.4)),
], "U1B", "LM358", (154, 150))
line([(167, 137), (170, 137), (170, 129), (132, 129), (132, 140)])
dot(132, 140)

# RV1 10k pot: +3V3 -> GND, wiper -> pin 5
XP = 185
vres(XP, 133, 153, "RV1", "10k pot")
line([(167, 143), (182.2, 143)])
ax.add_patch(Polygon([(183.6, 143), (181.6, 142.0), (181.6, 144.0)], closed=True,
                     fc=BODY, ec=BODY, lw=0.8, zorder=5))
vplus(XP, 133, "+3V3")
gnd(XP, 153)

# ------------------------------------------------------------------ output stage
XA = 244
line([(XO, 92), (180, 92)])
dot(XO, 92)
hres(180, 200, 92, "R5", "1k")
line([(200, 92), (XA, 92)])
zener(212, 92, 116, "D1", "3.3 V Zener")
dot(212, 92)
gnd(212, 116)
text(232, 90.6, "Vout", 7.5, "#005000", "left", "bottom", weight="bold")

# U2 KB2040
ax.add_patch(Rectangle((250, 84), 28, 24, fc=FILL, ec=BODY, lw=1.6, zorder=2))
text(264, 74.5, "U2", 7.5, REFC, "center")
text(264, 78.5, "KB2040", 8, REFC, "center", weight="bold")
line([(XA, 92), (250, 92)], BODY, 1.2)
text(251.5, 92, "A0", 7.5, PNAME)
line([(273, 84), (273, 80)], BODY, 1.2)
text(273, 86.5, "3V3", 7.5, PNAME, "center")
vplus(273, 80, "+3V3")
line([(264, 108), (264, 114)], BODY, 1.2)
text(264, 105.5, "GND", 7.5, PNAME, "center")
gnd(264, 114)

# BT1 12 V supply
XB = 30
line([(XB, 166), (XB, 173)], BODY, 1.2)
line([(XB - 3.2, 173), (XB + 3.2, 173)], BODY, 1.6)
line([(XB - 1.8, 174.8), (XB + 1.8, 174.8)], BODY, 2.8)
line([(XB, 174.8), (XB, 182)], BODY, 1.2)
text(XB + 4.2, 171.2, "+", 8, BODY, "center", weight="bold")
labels(XB + 6, 177, "BT1", "12 V supply")
vplus(XB, 166, "+12V")
gnd(XB, 182)

# title block
tb = (196, 174, 288, 201)
ax.add_patch(Rectangle((tb[0], tb[1]), tb[2] - tb[0], tb[3] - tb[1], fc="none", ec=BODY, lw=1.2, zorder=5))
for yy in (181, 187.5, 194):
    line([(tb[0], yy), (tb[2], yy)], BODY, 0.9)
text(198, 177.5, "Title: Load Cell LM358 Amplifier", 9, TXT, weight="bold")
text(198, 184.2, "Author: William Goldman  ·  ME30 Project 5", 7.5)
text(198, 190.8, "File: loadcell_amp_schematic", 7)
text(198, 197.5, "Size: A4    Rev: 1    Date: 2026-12-14", 7)
text(286, 197.5, "KiCad-style", 6, "#888888", "right", style="italic")

out = os.path.join(HERE, "loadcell_amp_schematic")
fig.savefig(out + ".png", dpi=200, facecolor=fig.get_facecolor())
fig.savefig(out + ".pdf", facecolor=fig.get_facecolor())
print("wrote", out + ".png / .pdf")
