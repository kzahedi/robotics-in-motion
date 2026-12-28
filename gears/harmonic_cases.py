"""Harmonic drive: one gear, three ratios. Each time another part is held: outer ring, thin ring, oval."""
from math import cos, pi, sin, tau
import numpy as np
from mathutils import Matrix
from motion.cases import Cases, cradle
from motion.gears import band, solid
from motion.teeth import Harmonic

def build(f):
    k = Cases(f, [(8.4, 6), (9.4, 50 / 7), (8.4, 30 / 7)]); h = Harmonic(3.5 / 42, 40); H = 2.42; D = .38; C = Matrix.Translation((0, 0, H)) @ Matrix.Rotation(pi / 2, 4, "X"); balls = 28; rim = -.05; rb = h.neutral + rim - .09; turn = cradle(f, H, 2.12)
    OVAL, THIN, RING = k.part("oval", ("drives", "drives", "held")), k.part("thin", ("driven", "held", "drives")), k.part("ring", ("held", "driven", "driven"))
    R = f.group(f.done(f.cut(f.cylinder(2.12, D, corners=192), solid(f, [tuple(map(float, p)) for p in h.ring()], D * 3)), RING, .006), *[f.done(f.cylinder(.05, .02, (1.99 * cos(tau * (i + .5) / 6), 1.99 * sin(tau * (i + .5) / 6), D / 2 + .005)), f.PIN, 0) for i in range(6)])
    n = len(h.flex(0)); flex, shape = band(f, D, n, THIN); shape(h.flex(0), h.inside(0, rim)); f.done(flex, THIN, 0); F = f.group(flex)
    back = f.group(f.done(f.cylinder(h.neutral - .12, .05, (0, 0, -.27)), THIN)); marks = [f.group(f.done(f.cylinder(.042, .02, (0, 0, D / 2 + .005)), f.PIN, 0)) for _ in range(5)]
    e = [((rb - .09 + h.m * cos(2 * a)) * cos(a), (rb - .09 + h.m * cos(2 * a)) * sin(a)) for a in np.linspace(0, tau, 192, endpoint=False)]; oval = f.cut(solid(f, e, .3, "oval"), *[f.cylinder(.3, 1, (x, 0, 0)) for x in (-.72, .72)])
    cam = f.group(f.done(oval, OVAL), f.done(f.cylinder(.3, .4), OVAL), f.done(f.cylinder(.16, .6, (0, 0, .02)), f.PIN)); B = [f.group(f.done(f.ball(.088), f.PIN, 0)) for _ in range(balls)]
    arc = lambda y, r, a, b: f.arc((0, y, H), (1, 0, 0), (0, 0, 1), r, a, b, both=False)[0]
    k.only(0, arc(-.42, .5, -20, 230) + arc(-.45, 1.55, 125, 65)); k.only(1, arc(-.42, .5, -20, 230) + arc(-.3, 2.38, 65, 125)); k.only(2, arc(-.45, 1.55, 125, 65) + arc(-.3, 2.38, 125, 65))
    f.stage((0, 0, 2.36), 1.7, high=10, side=-76, floor=3000)
    k.words("Harmonic|drive", [("20 : 1, backwards", "outer ring held, oval drives:|thin ring creeps back", [("oval", "20 rpm"), ("thin ring", "\u22121 rpm"), ("outer ring", "held")]), ("21 : 1", "thin ring held, oval drives:|outer ring creeps forward", [("oval", "21 rpm"), ("thin ring", "held"), ("outer ring", "1 rpm")]), ("1.05 : 1", "oval held, thin ring drives:|outer ring follows", [("oval", "held"), ("thin ring", "\u22124.2 rpm"), ("outer ring", "\u22124 rpm")])])
    def pose(t):
        a, b, c = k.done(t); W, T = 2 * a + 2.5 * b, -a / 10 - .3 * c; O = (W + 20 * T) / 21; q = tau * (W - O); G = C @ Matrix.Rotation(tau * O, 4, "Z")      # turns of oval, thin ring and outer ring: 21 outer = 20 thin + oval. q: the oval seen from the outer ring
        shape(h.flex(q), h.inside(q, rim)); F.matrix_world = R.matrix_world = G; turn(tau * O); cam.matrix_world = G @ Matrix.Rotation(q, 4, "Z"); back.matrix_world = G @ Matrix.Rotation(h.back(q), 4, "Z")
        for i, o in enumerate(marks): x, y = h.place(np.array([tau * i / 5 + h.back(q)]), 0., .03, q)[0]; o.matrix_world = G @ Matrix.Translation((x, y, 0))
        for i, o in enumerate(B): v = tau * i / balls + q * (57 / 28 + 1 / 6) / (4.5 + 1 / 6); r = rb + h.m * cos(2 * (v - q)); o.matrix_world = G @ Matrix.Translation((r * cos(v), r * sin(v), 0))
    return pose
