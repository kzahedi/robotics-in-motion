"""Spherical joint: turns about three axes. First one after the other, then all together."""
from math import radians
from mathutils import Matrix, Vector
from motion.look import shown, sway

def build(f):
    C = Vector((0, 0, 1.2)); f.seconds = 14
    f.done(f.cylinder(.75, .2, (0, 0, .1)), f.STILL, .03); f.done(f.cylinder(.24, .5, (0, 0, .42)), f.STILL); f.done(f.cut(f.ball(.78, C), f.ball(.64, C), f.box((3, 3, 2), (0, 0, 2.32))), f.STILL, .012)
    spin, spin_glow = f.arc(C + Vector((0, 0, 1.18)), (1, 0, 0), (0, 1, 0), .42, -160, 110); handle = f.done(f.join(f.cylinder(.24, .16, (0, 0, 2.75)), f.box((.95, .15, .13), (0, 0, 2.75))), f.MOVES, .03)
    turn = f.group(f.done(f.ball(.625, C), f.MOVES, 0), f.done(f.cylinder(.15, 1.1, (0, 0, 2.2)), f.MOVES), handle); lean = f.group(*spin)
    _, g1 = f.arc(C, (1, 0, 0), (0, 0, 1), 1.98, 62, 118); _, g2 = f.arc(C, (0, 1, 0), (0, 0, 1), 1.98, 62, 118); f.stage((0, 0, 1.55), 1.2)
    f.heading("Spherical|joint", "3 degrees of freedom", "turns about three axes"); all_ = lambda t: sway(t, 9.6, 13.8)
    a, b, c = (lambda t: 26 * (sway(t, .2, 3.2) + .8 * all_(t))), (lambda t: 26 * (sway(t, 3.3, 6.3) + .8 * sway(t, 9.9, 13.5))), (lambda t: 80 * (sway(t, 6.4, 9.4) - .8 * all_(t)))
    on = lambda i: lambda t: max(shown(t, .1 + 3.1 * i, 3.3 + 3.1 * i), shown(t, 9.5, 13.9)); [f.value(s, "°", v, on(i)) for i, (s, v) in enumerate((("α", a), ("β", b), ("γ", c)))]
    def pose(t):
        R = Matrix.Rotation(radians(a(t)), 4, "Y") @ Matrix.Rotation(radians(-b(t)), 4, "X"); lean.matrix_world = Matrix.Translation(C) @ R @ Matrix.Translation(-C); turn.matrix_world = Matrix.Translation(C) @ R @ Matrix.Rotation(radians(c(t)), 4, "Z") @ Matrix.Translation(-C); g1(on(0)(t)); g2(on(1)(t)); spin_glow(on(2)(t))
    return pose
