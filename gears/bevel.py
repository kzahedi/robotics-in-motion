"""Bevel gears: the axes meet at 90 degrees."""
from math import pi, tau
from mathutils import Matrix
from motion.gears import bevel_gear

def build(f):
    f.seconds = 10; m, a, b = .15, 12, 24; ra, rb = a * m / 2, b * m / 2; H = 1.95; X = .35; P = Matrix.Translation((X, 0, H))      # P: the point where the axes meet
    A, B = Matrix(((0, 0, -1, 0), (0, -1, 0, 0), (-1, 0, 0, 0), (0, 0, 0, 1))), Matrix.Diagonal((-1, 1, -1, 1)); x = X - 2.5
    f.done(f.box((4.9, 2.2, .16), (X - .55, 0, .08)), f.STILL, .03); f.done(f.cylinder(.34, .5, (X, 0, .4)), f.STILL, .02); f.done(f.cylinder(.13, 1.0, (X, 0, .85)), f.PIN)
    f.done(f.join(f.box((.18, .5, H), (x, 0, H / 2)), f.cylinder(.25, .18, (x, 0, H), "x")), f.STILL, .02); f.done(f.cylinder(.13, 1.55, (x + .6, 0, H), "x"), f.PIN)
    g1, g2 = bevel_gear(f, a, b, m, .6, .128, f.MOVES), bevel_gear(f, b, a, m, .6, .128, f.DRIVEN, 6)
    f.arc((X - 1.65, 0, H), (0, 1, 0), (0, 0, 1), ra + .4, 40, 140, both=False); f.arc((X, 0, H - ra), (1, 0, 0), (0, 1, 0), rb + .4, -35, -105, both=False)
    f.stage((X - .45, 0, 1.45), 1.72, high=26, side=-56, floor=3000); f.heading("Bevel|gears", "2 : 1", "the axes meet|at 90 degrees"); f.value("n₁", " rpm", lambda t: 12, lambda t: 1); f.value("n₂", " rpm", lambda t: 6, lambda t: 1)
    def pose(t): q = tau * 2 * t / 10; g1.matrix_world = P @ A @ Matrix.Rotation(-q, 4, "Z"); g2.matrix_world = P @ B @ Matrix.Rotation(pi / b + q * a / b, 4, "Z")
    return pose
