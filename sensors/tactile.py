"""Tactile skin: a grid of small cells, each one measures how hard it is pressed. The cells share the wires of their row and their column; press three corners of a rectangle, and the current finds a way that makes the fourth one look pressed (a ghost). A diode in each cell stops it."""
from math import cos, pi, sin, tau
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, ORANGE, Wire, ease, glow
from motion.panel import Picture, number, rainbow, row

N, D, TOP = 14, .19, .30; I = (np.arange(N) - (N - 1) / 2) * D; X, Y = np.meshgrid(I, I, indexing="ij"); BALL, FULL = .52, 5.0      # cells along one side, their distance, height; radius of the ball; newtons
A, B, C, E = (3, 3), (3, 10), (10, 10), (10, 3); SPOT = lambda q: (I[q[0]], I[q[1]]); PART2, DIODE, END = 8., 13., 17.
soft = lambda t, a, b, s=.6, e=None: ease((t - a) / s) * (1 - ease((t - b) / (e or s)))
load = lambda t: soft(t, .8, 6.55, .6, .3); held = lambda t: soft(t, 8.7, 15.95, .6, .3)
def path(t): u = ease((t - 1.6) / 4.8) * tau; return .55 * sin(u), .55 * sin(2 * u) * .8
def press(t):
    """How hard each cell is pressed, 0 to 1."""
    if t < PART2 - .4: x, y = path(t); k = load(t); return k * np.clip(1 - ((X - x) ** 2 + (Y - y) ** 2) / .36 ** 2, 0, 1)
    P = 0 * X
    for q in (A, B, C): x, y = SPOT(q); P = np.maximum(P, np.clip(1.25 - np.hypot(X - x, Y - y) / .2, 0, 1) * (np.hypot(X - x, Y - y) < .1))
    return P * held(t)
def ghost(t):
    """The fourth corner: the current goes through the other three cells one after the other, so a third is left."""
    return held(t) / 3 * (1 - ease((t - DIODE) / .4))
def seen(t): P = press(t).copy(); P[E] = max(P[E], ghost(t)) if t > PART2 else P[E]; return P
def build(f):
    f.seconds = 17.; side = N * D; f.done(f.box((side + .3, side + .3, .12), (0, 0, .06)), f.STILL, .03); f.done(f.box((side + .1, side + .1, .06), (0, 0, .15)), f.material("skin", (.02, .025, .035), 0, .6), .015); cells = Picture(f, N * N, 1.25, space=True, sides=.22)
    finger = f.group(f.done(f.ball(BALL), f.MOVES, 0)); pins = [f.group(f.done(f.cylinder(.05, .8, (0, 0, .4)), f.MOVES, .02), f.done(f.cylinder(.13, .08, (0, 0, .84)), f.MOVES, .02)) for _ in range(3)]; z = TOP + .13; way = Wire(f, 60, glow(f, ORANGE, 4)[0], .022)
    f.stage((0, 0, .32), 1.2, high=46, side=-62); f.heading("Tactile skin", "many small cells feel the pressure", "cells share their wires: three|pressed ones can make a ghost"); panel = Picture(f, N * N, 1.4)
    part = lambda t: 0 if t < PART2 - .4 else 1; count = lambda t: int((press(t) > .08).sum()); g = lambda t: ghost(t) > .08
    row(f, ("force", "pressed"), (lambda t: number(FULL * load(t), " N", 1), lambda t: f"{count(t)} cells"), lambda t: 1, part, 290); row(f, ("cells", "seen"), (lambda t: f"{count(t)} of {N * N}", lambda t: f"{count(t) + g(t)} cells"), lambda t: 2 if part(t) and g(t) else 1, part, 290)
    def pose(t):
        P, S = press(t), seen(t); c = np.where(S.ravel()[:, None] > .03, rainbow(.78 * (1 - S.ravel())), (.05, .09, .14)); gh = np.zeros((N, N), bool); gh[E] = t > PART2 and g(t); c = np.where(gh.ravel()[:, None], np.array([(1., .16, .02)]), c)
        cells.put(np.stack([X.ravel(), Y.ravel(), TOP - .075 - .075 * P.ravel()], 1), .15, c); panel.put(np.stack([204 + X.ravel() / D * 15.5, 925 - Y.ravel() / D * 15.5], 1), 14.2, c)
        x, y = path(t); lift = 1 - soft(t, 0, 6.8, .8); finger.matrix_world = Matrix.Translation((x, y, TOP + BALL - .07 + 2.7 * lift)); [setattr(o, "hide_render", t > 7.6 and t < 16.9 or lift > .999) for o in finger.children]
        k = 1 - soft(t, 7.9, 16.2, .8)
        for p, q in zip(pins, (A, B, C)): p.matrix_world = Matrix.Translation((*SPOT(q), TOP - .075 + 3.2 * k)); [setattr(o, "hide_render", k > .999) for o in p.children]
        if t > 10. and ghost(t) > .01:
            u = ease((t - 10.) / 1.4); K = [np.array((*SPOT(q), z)) for q in (E, C, B, A, E)]; L = np.linspace(0, 4 * u, 60); way.put([K[min(3, int(l))] + (K[min(3, int(l)) + 1] - K[min(3, int(l))]) * (l - min(3, int(l))) for l in L])
        else: way.hide()
    return pose
