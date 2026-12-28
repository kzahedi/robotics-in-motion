"""Harmonic drive: an oval presses a thin toothed ring into a stiff ring that has two teeth more. After one turn of the oval the thin ring is two teeth behind."""
from math import cos, pi, sin, tau
import numpy as np
from mathutils import Matrix
from motion.gears import band, loft, solid
from motion.teeth import Harmonic

def build(f):
    f.seconds = 12; h = Harmonic(3.5 / 42, 40); H = 2.35; D = .38; C = Matrix.Translation((0, 0, H)) @ Matrix.Rotation(pi / 2, 4, "X"); T, balls = 4, 28; rim = -.05; rb = h.neutral + rim - .09      # T turns of the oval move the thin ring by 8 teeth, a fifth of a turn: with five marks it looks the same again
    f.done(f.box((2.6, 1.0, .16), (0, .1, .08)), f.STILL, .03); f.done(f.box((1.1, .34, .5), (0, 0, .38)), f.STILL, .02)
    R = f.group(f.done(f.cut(f.cylinder(2.12, D, corners=192), solid(f, [tuple(map(float, p)) for p in h.ring()], D * 3)), f.STILL, .006)); R.matrix_world = C
    n = len(h.flex(0)); flex, shape = band(f, D, n, f.DRIVEN); shape(h.flex(0), h.inside(0, rim)); f.done(flex, f.DRIVEN, 0); F = f.group(flex); F.matrix_world = C
    back = f.group(f.done(f.cylinder(h.neutral - .12, .05, (0, 0, -.27)), f.DRIVEN)); marks = [f.group(f.done(f.cylinder(.042, .02, (0, 0, D / 2 + .005)), f.PIN, 0)) for _ in range(5)]
    e = [(q * cos(a), q * sin(a)) for a in np.linspace(0, tau, 192, endpoint=False) for q in [rb - .09 + h.m * cos(2 * a)]]; oval = f.cut(solid(f, e, .3, "oval"), *[f.cylinder(.3, 1, (x, 0, 0)) for x in (-.72, .72)])
    cam = f.group(f.done(oval, f.MOVES), f.done(f.cylinder(.3, .4), f.MOVES), f.done(f.cylinder(.16, .6, (0, 0, .02)), f.PIN)); B = [f.group(f.done(f.ball(.088), f.PIN, 0)) for _ in range(balls)]
    f.arc((0, -.42, H), (1, 0, 0), (0, 0, 1), .5, -20, 230, both=False); f.arc((0, -.3, H), (1, 0, 0), (0, 0, 1), 2.38, 125, 65, both=False)
    f.stage((0, 0, 2.3), 1.68, high=10, side=-76, floor=3000); f.heading("Harmonic|drive", "20 : 1", "per turn of the oval the thin|ring falls two teeth behind"); f.value("n₁", " rpm", lambda t: 20, lambda t: 1); f.value("n₂", " rpm", lambda t: -1, lambda t: 1)
    def pose(t):
        q = tau * T * t / 12; shape(h.flex(q), h.inside(q, rim)); cam.matrix_world = C @ Matrix.Rotation(q, 4, "Z"); back.matrix_world = C @ Matrix.Rotation(h.back(q), 4, "Z")
        for k, o in enumerate(marks): x, y = h.place(np.array([tau * k / 5 + h.back(q)]), 0., .03, q)[0]; o.matrix_world = C @ Matrix.Translation((x, y, 0))
        for k, o in enumerate(B): a = tau * (k + 53 * t / 12) / balls; r = rb + h.m * cos(2 * (a - q)); o.matrix_world = C @ Matrix.Translation((r * cos(a), r * sin(a), 0))
    return pose
