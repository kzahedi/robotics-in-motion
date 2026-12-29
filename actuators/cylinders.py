"""Hydraulic (oil) and pneumatic (air), two equal cylinders: both lift the same load with the same pressure. When more load is put on, the air is squeezed together and works like a spring; the oil hardly gives way.
Calculated for a piston of 50 mm: 100 kg need 5 bar, 150 kg need 7.5 bar. Air: pressure times volume stays the same. Oil: 1.4 GPa, so it gives way by a twentieth of a millimetre."""
from math import pi, radians
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, Dots, ease, glass, glow
from motion.panel import label, number, row

END = 18.; T = np.linspace(0, END, 9001); DT = T[1] - T[0]; AREA = pi * .025 ** 2; G, ATM = 9.81, 1.013e5; FULL = .300; U = 1.05 / FULL      # U: how long a metre is drawn
ON, OFF, OFF2 = 5.6, 11., 12.4      # the second weight is let go; it is lifted off slowly
amount = lambda t: .25 + .75 * (ease((t - .8) / 2.8) - ease((t - 14.2) / 2.8))
extra = lambda t: 50. * (0 if t < ON else 1 - ease((t - OFF) / (OFF2 - OFF)))
def simulate():
    p0 = ATM + 100 * G / AREA; h, v, H, P = FULL * amount(0), 0., [], []
    for t in T:
        p = p0 * FULL * amount(t) / h; m = 100 + (50 if ON <= t < OFF2 else 0); v += DT * ((p - ATM) * AREA - (100 + extra(t)) * G - 420 * v) / m; h += v * DT; H.append(h); P.append((p - ATM) / 1e5)
    return np.array(H), np.array(P)
AIR, BAR = simulate(); at = lambda A, t: float(np.interp(t, T, A)); oil = lambda t: FULL * amount(t) * (1 - (extra(t) * G / AREA) / 1.4e9); oil_bar = lambda t: (100 + extra(t)) * G / AREA / 1e5

def build(f):
    f.seconds = END; X = (-.82, .82); Z0, R, THICK, ROD = .30, .34, .15, 1.12; g = glass(f, (.75, .88, .95), .13); amber = glass(f, (.42, .33, .002), .88); air = glass(f, (.20, .55, .80), .20); dark = f.material("dark", (.03, .032, .04), .2, .45); heavy = f.material("heavy", (.16, .17, .20), .6, .4)
    f.done(f.box((3.3, 1.2, .12), (0, 0, .06)), f.STILL, .03); sides = []
    for x, fluid in zip(X, (amber, air)):
        f.done(f.cylinder(R + .1, .18, (x, 0, .21)), f.STILL, .015); f.done(f.cut(f.cylinder(R + .05, 1.46, (x, 0, Z0 + .73), corners=128), f.cylinder(R, 2, (x, 0, Z0 + .73), corners=128)), g, 0)
        f.done(f.cut(f.cylinder(R + .1, .12, (x, 0, Z0 + 1.50)), f.cylinder(.10, .5, (x, 0, Z0 + 1.50))), f.STILL, .015); f.done(f.cylinder(.055, .42, (x, -R - .16, .21), "y"), f.PIN, .006); f.done(f.cylinder(.09, .08, (x, -R - .36, .21), "y"), dark, .008)
        column = f.group(f.done(f.cylinder(R - .004, 1, (0, 0, .5), corners=128), fluid, 0))
        piston = f.group(f.done(f.cylinder(R - .004, THICK, (0, 0, THICK / 2), corners=128), f.MOVES, .012), f.done(f.cylinder(.09, ROD, (0, 0, THICK + ROD / 2)), f.PIN, .006), f.done(f.cylinder(.46, .07, (0, 0, THICK + ROD + .035)), f.DRIVEN, .012), f.done(f.cylinder(.42, .30, (0, 0, THICK + ROD + .22)), heavy, .02))
        w = label(f, "100 kg", (0, -.424, THICK + ROD + .215), .16, f.flat((1, 1, 1), 1.2)); w.rotation_euler = (pi / 2, 0, 0); w.parent = piston
        more = f.group(f.done(f.cylinder(.36, .17, (0, 0, .085)), heavy, .02), f.done(f.cylinder(.012, 5, (0, 0, 2.67)), f.PIN, 0)); w = label(f, "50 kg", (0, -.366, .085), .14, f.flat((1, 1, 1), 1.2)); w.rotation_euler = (pi / 2, 0, 0); w.parent = more
        n = label(f, "hydraulic" if fluid is amber else "pneumatic", (x + .48, -.605, .058), .13, f.flat((1, 1, 1), 1.2)); n.rotation_euler = (pi / 2, 0, 0); sides.append((x, column, piston, more))
    rng = np.random.default_rng(3); N = 90; r, a = (R - .05) * np.sqrt(rng.random(N)), 2 * pi * rng.random(N); PX, PY, PZ = r * np.cos(a), r * np.sin(a), (np.arange(N) + .5) / N; dots = Dots(f, N, glow(f, BLUE, 2.2)[0], .016, 2)
    f.stage((0, 0, 1.52), 1.52, high=13, side=-78, floor=3000); f.heading("Hydraulic or|pneumatic", "force = pressure x area", "hydraulic: oil hardly gives way,|pneumatic: air works like a spring")
    soft = lambda t: 2 if at(AIR, t) < .93 * FULL * amount(t) else 1
    row(f, ["load"], [lambda t: "150 kg" if ON <= t < OFF2 - .3 else "100 kg"], lambda t: 1, column=360); row(f, ["hydraulic"], [lambda t: f"{oil_bar(t):.1f} bar   {1000 * oil(t):.0f} mm"], lambda t: 1, column=360); row(f, ["pneumatic"], [lambda t: f"{at(BAR, t):.1f} bar   {1000 * at(AIR, t):.0f} mm"], soft, column=360)
    hang = lambda t: 2.6 * (1 - ease((t - 3.9) / (ON - 3.9)) + ease((t - OFF2) / 1.5))      # how far the second weight is above the first
    def pose(t):
        for (x, column, piston, more), h in zip(sides, (oil(t), at(AIR, t))):
            z = Z0 + h * U; column.matrix_world = Matrix.Translation((x, 0, Z0 + .002)) @ Matrix.Diagonal((1, 1, h * U - .004, 1)); piston.matrix_world = Matrix.Translation((x, 0, z)); more.matrix_world = Matrix.Translation((x, 0, z + THICK + ROD + .372 + hang(t)))
            for o in more.children: o.hide_render = hang(t) > 2.59
        h = at(AIR, t) * U; dots.put(np.stack([X[1] + PX, PY, Z0 + PZ * h], 1), 1.)
    return pose
