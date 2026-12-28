"""Prismatic joint: slides along one axis."""
from math import cos, tau
from mathutils import Matrix

def build(f):
    f.seconds = 8; f.done(f.box((1.5, 1.3, .2), (0, 0, .1)), f.STILL); f.done(f.cut(f.box((.95, .95, 1.35), (0, 0, .85)), f.box((.6, .6, 2), (0, 0, 1.3))), f.STILL, .03)
    g = f.group(f.done(f.box((.585, .585, 1.4), (0, 0, 1.0)), f.MOVES, .03), f.done(f.box((.8, .8, .14), (0, 0, 1.75)), f.MOVES, .03)); f.straight((1.05, .35, 1.55), (1.05, .35, 2.65)); f.stage((0, 0, 1.3), 1.1)
    f.heading("Prismatic|joint", "1 degree of freedom", "slides along one axis"); d = lambda t: .37 - .33 * cos(tau * t / 8); f.value("d", " mm", lambda t: d(t) * 100, lambda t: 1)
    def pose(t): g.matrix_world = Matrix.Translation((0, 0, d(t)))
    return pose
