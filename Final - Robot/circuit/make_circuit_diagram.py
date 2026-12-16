"""
Draws the KiCad-style schematic for the rail robot drive electronics.

    python make_circuit_diagram.py   ->  circuit_diagram.png / .pdf

Pin numbers come from ../pi/robot_server.py (single source of truth) and are
converted to physical header pins with the table below, so the drawing can't
disagree with the code.
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "pi"))
import robot_server as rs  # noqa: E402  (no GPIO is touched at import)

# ---------------------------------------------------------------------------
# Raspberry Pi 40-pin header: physical pin -> function (same on Pi 2/3/4/5/Zero)
# ---------------------------------------------------------------------------
HEADER = {
    1: "3V3", 2: "5V", 3: "GPIO2", 4: "5V", 5: "GPIO3", 6: "GND", 7: "GPIO4", 8: "GPIO14",
    9: "GND", 10: "GPIO15", 11: "GPIO17", 12: "GPIO18", 13: "GPIO27", 14: "GND",
    15: "GPIO22", 16: "GPIO23", 17: "3V3", 18: "GPIO24", 19: "GPIO10", 20: "GND",
    21: "GPIO9", 22: "GPIO25", 23: "GPIO11", 24: "GPIO8", 25: "GND", 26: "GPIO7",
    27: "GPIO0", 28: "GPIO1", 29: "GPIO5", 30: "GND", 31: "GPIO6", 32: "GPIO12",
    33: "GPIO13", 34: "GND", 35: "GPIO19", 36: "GPIO16", 37: "GPIO26", 38: "GPIO20",
    39: "GND", 40: "GPIO21",
}
BCM_TO_PHYS = {int(v[4:]): k for k, v in HEADER.items() if v.startswith("GPIO")}
assert len(BCM_TO_PHYS) == 28

# Signals, in the order of the L298N's 6-pin control header (ENA IN1 IN2 IN3 IN4 ENB)
SIGNALS = [
    ("ENA", rs.DRIVE_ENA), ("IN1", rs.DRIVE_IN1), ("IN2", rs.DRIVE_IN2),
    ("IN3", rs.LIFT_IN3), ("IN4", rs.LIFT_IN4), ("ENB", rs.LIFT_ENB),
]
GND_PIN = 34

# --- consistency checks -----------------------------------------------------
bcms = [b for _, b in SIGNALS]
assert len(set(bcms)) == 6, "duplicate GPIO"
assert not set(bcms) & {0, 1, 2, 3, 14, 15}, "uses ID-EEPROM / I2C / UART pin"
assert rs.DRIVE_ENA in {12, 13, 18, 19}, "drive EN should be HW-PWM capable"
assert HEADER[GND_PIN] == "GND"
PHYS = {name: BCM_TO_PHYS[b] for name, b in SIGNALS}

# ---------------------------------------------------------------------------
# KiCad-ish drawing primitives  (units ~ mm, y grows downward)
# ---------------------------------------------------------------------------
W, H = 384, 216
WIRE, BODY, FILL = "#008400", "#840000", "#FFFFC2"
PNUM, PNAME, REFC, TXT, NC = "#A90000", "#006464", "#006464", "#222222", "#0000C8"
FUT = "#8a8a8a"

fig = plt.figure(figsize=(25.6, 14.4), dpi=150)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(H, 0)
ax.set_aspect("equal")
ax.axis("off")
fig.patch.set_facecolor("#F5F4EF")


def line(pts, color=WIRE, lw=1.7, ls="-", z=3):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, ls=ls, solid_capstyle="round", zorder=z)


def dot(x, y, color=WIRE):
    ax.add_patch(Circle((x, y), 0.9, color=color, zorder=6))


def text(x, y, s, size=10, color=TXT, ha="left", va="center", weight="normal", style="normal", rot=0, z=7):
    ax.text(x, y, s, fontsize=size, color=color, ha=ha, va=va, fontweight=weight,
            fontstyle=style, rotation=rot, zorder=z, family="DejaVu Sans")


def section(x, y, s):
    text(x, y, s, size=15, weight="bold", color="#333333")


def ic(x0, y0, x1, y1, ref, value, pins, dashed=False):
    """pins: (side, coord, num, name).  side in L/R/B.  Returns name -> pin end."""
    edge = FUT if dashed else BODY
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#F7F7F7" if dashed else FILL,
                           ec=edge, lw=2, ls="--" if dashed else "-", zorder=2))
    cx = (x0 + x1) / 2
    text(cx, y0 - 7.5, ref, size=12, color=FUT if dashed else REFC, ha="center")
    text(cx, y0 - 3.3, value, size=12.5, color=FUT if dashed else REFC, ha="center", weight="bold")
    ends = {}
    L = 6
    for side, c, num, name in pins:
        pc = FUT if dashed else BODY
        if side == "L":
            line([(x0 - L, c), (x0, c)], pc, 1.6)
            text(x0 - L / 2, c - 1.6, str(num), 8.5, FUT if dashed else PNUM, "center", "bottom")
            text(x0 + 1.5, c, name, 11, FUT if dashed else PNAME)
            ends[name] = (x0 - L, c)
        elif side == "R":
            line([(x1, c), (x1 + L, c)], pc, 1.6)
            text(x1 + L / 2, c - 1.6, str(num), 8.5, FUT if dashed else PNUM, "center", "bottom")
            text(x1 - 1.5, c, name, 11, FUT if dashed else PNAME, "right")
            ends[name] = (x1 + L, c)
        elif side == "B":
            line([(c, y1), (c, y1 + L)], pc, 1.6)
            text(c + 1.0, y1 + L / 2, str(num), 8.5, PNUM, "left")
            text(c, y1 - 2.2, name, 11, PNAME, "center")
            ends[name] = (c, y1 + L)
    return ends


def gnd(x, y):
    line([(x, y), (x, y + 2.5)], BODY, 1.6)
    ax.add_patch(Polygon([(x - 2.4, y + 2.5), (x + 2.4, y + 2.5), (x, y + 5.2)],
                         closed=True, fc="none", ec=BODY, lw=1.6, zorder=4))


def no_connect(x, y):
    d = 1.4
    line([(x - d, y - d), (x + d, y + d)], NC, 1.8)
    line([(x - d, y + d), (x + d, y - d)], NC, 1.8)


def motor(cx, cy, ref, value, sub):
    r = 6.0
    ax.add_patch(Circle((cx, cy), r, fc=FILL, ec=BODY, lw=2, zorder=4))
    text(cx, cy, "M", 15, BODY, "center", weight="bold")
    line([(cx, cy - r - 6), (cx, cy - r)], BODY, 1.6)
    line([(cx, cy + r), (cx, cy + r + 6)], BODY, 1.6)
    text(cx + 1, cy - r - 3, "1", 8.5, PNUM)
    text(cx + 1, cy + r + 3, "2", 8.5, PNUM)
    text(cx + 10, cy - 4, ref, 12, REFC)
    text(cx + 10, cy + 0.5, value, 12, REFC, weight="bold")
    text(cx + 10, cy + 5, sub, 10, TXT, style="italic")
    return (cx, cy - r - 6), (cx, cy + r + 6)


def battery(x, ytop, ref, lines_):
    """Two-cell battery, + at top. Returns (top, bottom) pin ends."""
    line([(x, ytop), (x, ytop + 4)], BODY, 1.6)
    y = ytop + 4
    for i in range(2):
        line([(x - 5, y), (x + 5, y)], BODY, 2.0)          # long = +
        line([(x - 2.6, y + 2), (x + 2.6, y + 2)], BODY, 3.6)  # short = -
        if i == 0:
            line([(x, y + 2), (x, y + 4)], BODY, 1.0, ":")
        y += 4
    line([(x, y - 2), (x, y + 2)], BODY, 1.6)
    text(x + 7.5, ytop + 4, "+", 13, BODY, "center", weight="bold")
    for i, s in enumerate(lines_):
        text(x - 8, ytop + 5 + i * 4.2, s, 12 if i < 2 else 10, REFC if i < 2 else TXT, ha="right",
             weight="bold" if i == 1 else "normal")
    return (x, ytop), (x, y + 2)


def switch(x, ya, yb, ref, value):
    """Vertical SPST: terminals at ya (top) and yb (bottom)."""
    line([(x, ya), (x, ya + 2)], BODY, 1.6)
    line([(x, yb - 2), (x, yb)], BODY, 1.6)
    for yy in (ya + 2.8, yb - 2.8):
        ax.add_patch(Circle((x, yy), 0.8, fc="white", ec=BODY, lw=1.4, zorder=5))
    line([(x, yb - 3.6), (x - 4, ya + 3.2)], BODY, 1.8)
    text(x - 6, (ya + yb) / 2 - 2, ref, 12, REFC, "right")
    text(x - 6, (ya + yb) / 2 + 2.2, value, 10.5, REFC, "right")


# ---------------------------------------------------------------------------
# Sheet frame
# ---------------------------------------------------------------------------
ax.add_patch(Rectangle((3, 3), W - 6, H - 6, fc="none", ec=BODY, lw=1.4))
ax.add_patch(Rectangle((5.5, 5.5), W - 11, H - 11, fc="none", ec=BODY, lw=1.0))
for i in range(1, 7):
    xx = 5.5 + (W - 11) * i / 6
    if i < 6:
        line([(xx, 3), (xx, 5.5)], BODY, 1.0)
    text(xx - (W - 11) / 12, 4.3, str(i), 7, BODY, "center")

# ---------------------------------------------------------------------------
# U1 Raspberry Pi
# ---------------------------------------------------------------------------
section(14, 16, "CONTROLLER")
PI = (72, 44, 128, 116)
sig_y = {n: 50 + 9 * i for i, (n, _) in enumerate(SIGNALS)}   # 50..95
gnd_y = 108
pi_pins = [("R", sig_y[n], PHYS[n], f"GPIO{b}" + (" / PWM" if n.startswith("EN") else ""))
           for n, b in SIGNALS]
pi_pins += [("R", gnd_y, GND_PIN, "GND")]
pi_pins += [("L", 52, "USB-C", "5V power in"),
            ("L", 96, "USB-A", "USB port")]
pi = ic(*PI, "U1", "Raspberry Pi (40-pin header)", pi_pins)

# BT2 USB power bank -> Pi
ax.add_patch(Rectangle((14, 45), 30, 14, fc=FILL, ec=BODY, lw=2, zorder=2))
text(29, 41.5, "BT2", 12, REFC, "center")
text(29, 49.5, "5 V USB", 11, REFC, "center", weight="bold")
text(29, 54.5, "power bank", 11, REFC, "center", weight="bold")
line([(44, 52), (pi["5V power in"][0], 52)], "#333333", 3.2)
text(46, 49.2, "USB cable", 9, TXT, style="italic")
text(14, 65, "Pi's own supply, separate from\nthe motor battery (USB-C on Pi 4/5,\nmicro-USB on Pi 3 / Zero 2 W).", 9.5, TXT, va="top")

# KB2040 load cell board: plain USB cable to the Pi (serial data + 5 V power + GND)
kb = ic(14, 88, 40, 106, "U3", "KB2040 (load cell)", [("R", 96, "USB-C", "USB")])
text(16, 101.5, "A0 ← amp", 9.5, PNAME)
line([kb["USB"], (pi["USB port"][0], 96)], "#333333", 3.2)
text(48, 93.2, "USB cable", 9, TXT, style="italic")
text(14, 112, "Readings stream to the Pi as USB serial\n(/dev/ttyACM0) and show on the control page.\nThe cable also powers the KB2040.", 9.5, TXT, va="top")

# ---------------------------------------------------------------------------
# U2 L298N
# ---------------------------------------------------------------------------
section(160, 16, "MOTOR DRIVER")
L2 = (186, 42, 244, 132)
l298_pins = [("L", sig_y[n], "", n) for n, _ in SIGNALS]   # module header pins are unnumbered
l298_pins += [("R", 49, "", "OUT1"), ("R", 73, "", "OUT2"), ("R", 89, "", "OUT3"), ("R", 113, "", "OUT4")]
l298_pins += [("B", 200, "", "+12V"), ("B", 215, "", "GND"), ("B", 230, "", "+5V")]
u2 = ic(*L2, "U2", "L298N dual H-bridge module", l298_pins)
text(215, 112, "jumpers:", 9.5, TXT, "center", weight="bold")
text(215, 116.5, "ENA, ENB  REMOVED", 9.5, "#B00000", "center")
text(215, 121, "5V-EN  ON", 9.5, "#006400", "center")

# Pi -> L298N control wires (straight across, same order as the module header)
for n, _ in SIGNALS:
    (xa, ya), (xb, yb) = pi[f"GPIO{dict(SIGNALS)[n]}" + (" / PWM" if n.startswith("EN") else "")], u2[n]
    line([(xa, ya), (xb, yb)])
    text((xa + xb) / 2, ya - 1.3, n, 9.5, "#005000", "center", "bottom", weight="bold")

# ---------------------------------------------------------------------------
# Motors
# ---------------------------------------------------------------------------
section(276, 16, "MOTORS")
m1_top, m1_bot = motor(300, 61, "M1", "DRIVE motor", "12 V DC, moves robot along rail")
m2_top, m2_bot = motor(300, 101, "M2", "LIFT motor", "12 V DC, winch (Stage 2)")
for out, pin in (("OUT1", m1_top), ("OUT2", m1_bot), ("OUT3", m2_top), ("OUT4", m2_bot)):
    line([u2[out], (pin[0], u2[out][1])])

# ---------------------------------------------------------------------------
# Motor power + common ground
# ---------------------------------------------------------------------------
section(160, 146, "MOTOR POWER")
x12 = 200
sw_top, sw_bot = 146, 160
switch(x12, sw_top, sw_bot, "SW1", "power switch")
line([u2["+12V"], (x12, sw_top)])
bt_top, bt_bot = battery(x12, 166, "BT1", ["BT1", "11.1 V battery", "(Nolop 11 V pack,", "or 12 V adapter)"])
line([(x12, sw_bot), bt_top])
gy = 196
line([bt_bot, (x12, gy), (u2["GND"][0], gy), u2["GND"]])
dot(x12, gy)
gnd(u2["GND"][0], gy)
dot(u2["GND"][0], gy)
no_connect(*u2["+5V"])
text(u2["+5V"][0] + 3, u2["+5V"][1] + 1.5, "+5V out: NOT connected\n(never to the Pi)", 9.5, NC, va="top")

# Pi GND -> common ground (explicit wire, the #1 cause of "nothing moves")
gx = 150
line([pi["GND"], (gx, gnd_y), (gx, gy), (x12, gy)])
text(gx + 1.5, 128, "COMMON GROUND\n(Pi GND ↔ L298N GND)\nrequired!", 10, "#B00000", weight="bold", va="top")

# ---------------------------------------------------------------------------
# Header map (physical pins)
# ---------------------------------------------------------------------------
section(14, 132, "PI HEADER MAP")
text(14, 138, "Looking down at the Pi, header along the top edge, USB ports on the right.  Pin 1 = square pad.",
     9.5, TXT)
hx0, hy_top, hy_bot, dx = 22, 160, 167, 5.8
used = {PHYS[n]: n for n in PHYS}
used[GND_PIN] = "GND"
reserved = {}
for pin, fn in HEADER.items():
    col = (pin - 1) // 2
    x = hx0 + col * dx
    y = hy_top if pin % 2 == 0 else hy_bot
    if pin in used:
        fc, ec, tc = ("#222" if used[pin] == "GND" else "#2E7D32"), "#111", "white"
    elif pin in reserved:
        fc, ec, tc = "white", FUT, FUT
    elif fn == "GND":
        fc, ec, tc = "#bbbbbb", "#777", "#333"
    elif fn == "5V":
        fc, ec, tc = "#f4b4b4", "#b55", "#600"
    elif fn == "3V3":
        fc, ec, tc = "#f8d9a8", "#c80", "#640"
    else:
        fc, ec, tc = "white", "#aaa", "#777"
    if pin == 1:
        ax.add_patch(Rectangle((x - 2.4, y - 2.4), 4.8, 4.8, fc=fc, ec=ec, lw=1.3, zorder=4))
    else:
        ax.add_patch(Circle((x, y), 2.4, fc=fc, ec=ec, lw=1.3, ls="--" if pin in reserved else "-", zorder=4))
    text(x, y, str(pin), 6.5, tc, "center", z=8)
    label = used.get(pin) or reserved.get(pin)
    if label:
        ly = y - 4.3 if pin % 2 == 0 else y + 4.3
        text(x, ly, label, 8.5, "#2E7D32" if pin in used and label != "GND" else ("#111" if pin in used else FUT),
             "center", "bottom" if pin % 2 == 0 else "top", weight="bold")
ax.add_patch(FancyBboxPatch((hx0 - 4, hy_top - 4), 19 * dx + 8, hy_bot - hy_top + 8,
                            boxstyle="round,pad=0.5", fc="none", ec="#999", lw=1, zorder=1))
lg = [("#2E7D32", "used: L298N signal"), ("#222", "used: GND"), ("#f4b4b4", "5V"),
      ("#f8d9a8", "3V3"), ("#bbbbbb", "other GND")]
for i, (c, s) in enumerate(lg):
    lx = 22 + i * 24
    ax.add_patch(Circle((lx, 180), 1.6, fc=c, ec="#555", lw=0.8, zorder=4))
    text(lx + 2.8, 180, s, 8.5)
rows = "   ".join(f"{n} = GPIO{b} (pin {PHYS[n]})" for n, b in SIGNALS[:3])
rows2 = "   ".join(f"{n} = GPIO{b} (pin {PHYS[n]})" for n, b in SIGNALS[3:])
text(14, 188, rows, 9.5, TXT)
text(14, 193, rows2 + f"   GND = pin {GND_PIN}", 9.5, TXT)
text(14, 198.5, "Code uses BCM GPIO numbers; wires go to the physical pin numbers.", 9.5, TXT, style="italic")

# ---------------------------------------------------------------------------
# Notes + truth table
# ---------------------------------------------------------------------------
section(262, 128, "NOTES")
notes = [
    "1. Wire with SW1 OFF and the Pi unplugged.",
    "2. Remove the ENA / ENB jumpers so the Pi's PWM sets speed.",
    "   Keep the 5V-EN jumper ON (powers the L298N logic from 12 V).",
    "3. Pi GND must connect to L298N GND.",
    "4. Pi 3.3 V outputs are a valid HIGH for the L298N (V_IH ≥ 2.3 V).",
    "5. The L298N drops ~2 V: motors see ~9-10 V from an 11 V pack.",
    "6. Drives the wrong way? Swap the M1 wires or set DRIVE_INVERT.",
]
for i, s in enumerate(notes):
    text(262, 135 + i * 4.6, s, 9.8)
text(262, 170, "ENx = PWM duty    INa  INb   result", 9.5, TXT, weight="bold", z=7)
for i, s in enumerate(["   > 0             1     0    forward (+)",
                       "   > 0             0     1    reverse (−)",
                       "     0             0     0    coast (off)"]):
    text(262, 174.3 + i * 4.0, s, 9.5, TXT)

# Title block
tb = (262, 188, 376, 208)
ax.add_patch(Rectangle((tb[0], tb[1]), tb[2] - tb[0], tb[3] - tb[1], fc="none", ec=BODY, lw=1.4, zorder=5))
for yy in (194, 199, 204):
    line([(tb[0], yy), (tb[2], yy)], BODY, 1.0)
text(264, 191, "Title: Rail Robot – Drive Electronics", 12.5, TXT, weight="bold")
text(264, 196.6, "Author: William Goldman - ME30  ·  Project 5, Stage 1", 10.5)
text(264, 201.6, "Wires with matching names are the same connection. All GND symbols are common.", 9)
text(264, 206.2, "Rev 1  ·  2026-12-12", 10)

out = os.path.join(HERE, "circuit_diagram")
fig.savefig(out + ".png", dpi=150, facecolor=fig.get_facecolor())
fig.savefig(out + ".pdf", facecolor=fig.get_facecolor())
print("pins:", {n: f"GPIO{b} -> phys {PHYS[n]}" for n, b in SIGNALS}, "GND -> phys", GND_PIN)
print("wrote", out + ".png / .pdf")
