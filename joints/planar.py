"""Planar joint: slides in two directions and turns about one axis. First one after the other, then all together."""
from math import radians
from mathutils import Matrix
from motion.look import shown, sway

def build(f):
    f.seconds = 14; f.done(f.box((3.4, 3.4, .2), (0, 0, .1)), f.STILL, .03)
    for k in range(-3, 4): f.done(f.box((3.3, .012, .004), (0, k * .48, .2015)), f.LINE, 0); f.done(f.box((.012, 3.3, .004), (k * .48, 0, .2015)), f.LINE, 0)
    spin, g3 = f.arc((0, 0, .86), (1, 0, 0), (0, 1, 0), .48, -150, 100); block = f.group(f.done(f.box((.95, .95, .3), (0, 0, .355)), f.MOVES, .04), f.done(f.cylinder(.2, .3, (0, 0, .62)), f.MOVES, .03)); over = f.group(*spin)
    _, g1 = f.straight((-.85, -1.45, .3), (.85, -1.45, .3)); _, g2 = f.straight((1.45, -.85, .3), (1.45, .85, .3)); f.stage((0, 0, .35), 1.2); f.heading("Planar|joint", "3 degrees of freedom", "slides in two directions,|turns about one axis")
    all_ = (9.6, 13.8); x, y, q = (lambda t: .62 * (sway(t, .2, 3.2) + .8 * sway(t, *all_))), (lambda t: .62 * (sway(t, 3.3, 6.3) + .8 * sway(t, 9.9, 13.5))), (lambda t: 85 * (sway(t, 6.4, 9.4) - .8 * sway(t, *all_)))
    on = lambda i: lambda t: max(shown(t, .1 + 3.1 * i, 3.3 + 3.1 * i), shown(t, 9.5, 13.9)); f.value("x", " mm", lambda t: x(t) * 100, on(0)); f.value("y", " mm", lambda t: y(t) * 100, on(1)); f.value("φ", "°", q, on(2))
    def pose(t): T = Matrix.Translation((x(t), y(t), 0)); over.matrix_world = T; block.matrix_world = T @ Matrix.Rotation(radians(q(t)), 4, "Z"); g1(on(0)(t)); g2(on(1)(t)); g3(on(2)(t))
    return pose
