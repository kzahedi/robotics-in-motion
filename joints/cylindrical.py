"""Cylindrical joint: turns and slides, each on its own. First turning, then sliding, then both."""
from math import radians
from mathutils import Matrix
from motion.look import shown, sway, swing

def build(f):
    f.seconds = 11; f.done(f.cylinder(.85, .16, (0, 0, .08)), f.STILL, .03); f.done(f.cut(f.cylinder(.62, 1.15, (0, 0, .73)), f.cylinder(.325, 2, (0, 0, 1.2)), f.box((1.2, 1.2, 1.6), (.6, -.6, .8))), f.STILL, .02)
    g = f.group(f.done(f.cut(f.cylinder(.31, 1.85, (0, 0, 1.68)), f.box((.07, .1, 1.4), (.2, -.27, 1.75))), f.MOVES), f.done(f.join(f.cylinder(.42, .16, (0, 0, 2.62)), f.box((1.05, .17, .13), (0, 0, 2.62))), f.MOVES, .03))
    _, g1 = f.arc((0, 0, 1.75), (1, 0, 0), (0, 1, 0), .66, -160, 70); _, g2 = f.straight((1.05, .35, 1.45), (1.05, .35, 2.65)); f.stage((0, 0, 1.35), 1.1); f.heading("Cylindrical|joint", "2 degrees of freedom", "turns and slides,|independently")
    q, d = (lambda t: 110 * (sway(t, .2, 3.4) + sway(t, 6.9, 10.8))), (lambda t: -.48 * (swing(t, 3.5, 6.7) + swing(t, 6.9, 8.85) + swing(t, 8.85, 10.8))); a, b = (lambda t: max(shown(t, .1, 3.5), shown(t, 6.8, 10.9))), (lambda t: max(shown(t, 3.4, 6.8), shown(t, 6.8, 10.9)))
    f.value("φ", "°", q, a); f.value("d", " mm", lambda t: d(t) * 100, b)
    def pose(t): g.matrix_world = Matrix.Translation((0, 0, d(t))) @ Matrix.Rotation(radians(q(t)), 4, "Z"); g1(a(t)); g2(b(t))
    return pose
