"""Spur gears: the small gear drives the large one. Half as fast, twice as strong."""
from math import pi, radians, tau
from mathutils import Matrix
from motion.gears import gear

def build(f):
    f.seconds = 10; m, a, b = .15, 12, 24; ra, rb = a * m / 2, b * m / 2; UP = Matrix.Rotation(pi / 2, 4, "X"); H = 2.05; X1, X2 = -1.55, -1.55 + ra + rb
    f.done(f.box((4.6, .9, .16), (.25, .25, .08)), f.STILL, .03)
    for x in (X1, X2): f.done(f.join(f.box((.42, .16, H), (x, .42, H / 2)), f.cylinder(.21, .16, (x, .42, H), "y")), f.STILL, .02); f.done(f.cylinder(.11, .95, (x, .02, H), "y"), f.PIN)
    g1, g2 = f.group(*gear(f, a, m, .38, .115, f.MOVES)), f.group(*gear(f, b, m, .38, .115, f.DRIVEN, 6))
    f.arc((X1, -.3, H), (1, 0, 0), (0, 0, 1), ra + .42, 215, 85, both=False); f.arc((X2, -.3, H), (1, 0, 0), (0, 0, 1), rb + .36, 30, 100, both=False)
    f.stage((.15, 0, 1.95), 1.78, high=12, side=-74, floor=3000); f.heading("Spur|gears", "2 : 1", "half the speed,|twice the torque"); f.value("n₁", " rpm", lambda t: 12, lambda t: 1); f.value("n₂", " rpm", lambda t: 6, lambda t: 1)
    def pose(t):
        q = -tau * 2 * t / 10; g1.matrix_world = Matrix.Translation((X1, 0, H)) @ UP @ Matrix.Rotation(q, 4, "Z"); g2.matrix_world = Matrix.Translation((X2, 0, H)) @ UP @ Matrix.Rotation(pi + pi / b - q * a / b, 4, "Z")
    return pose
