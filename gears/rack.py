"""Rack and pinion: turning becomes sliding."""
from math import degrees, pi, sin, tau
from mathutils import Matrix
from motion.gears import gear, rack

def build(f):
    f.seconds = 8; m, z = .16, 16; r = z * m / 2; UP = Matrix.Rotation(pi / 2, 4, "X"); Z = .62; H = Z + r
    f.done(f.box((4.6, .9, .16), (0, .1, .08)), f.STILL, .03); f.done(f.cut(f.box((4.2, .62, .3), (0, 0, .28)), f.box((5, .42, .3), (0, 0, .36))), f.STILL, .015)
    f.done(f.join(f.box((.42, .16, H), (0, .46, H / 2)), f.cylinder(.21, .16, (0, .46, H), "y")), f.STILL, .02); f.done(f.cylinder(.13, 1.0, (0, .04, H), "y"), f.PIN)
    g = f.group(*gear(f, z, m, .38, .135, f.MOVES, 6)); k = f.group(rack(f, 7, m, .38, .38, f.DRIVEN)); f.arc((0, -.3, H), (1, 0, 0), (0, 0, 1), r + .4, 35, 145); f.straight((-.9, -.75, .3), (.9, -.75, .3))
    f.stage((.1, 0, 1.5), 1.62, high=13, side=-72, floor=3000); f.heading("Rack|and pinion", "turning becomes sliding", "one turn moves the rack|by the pinion's circumference")
    q = lambda t: .75 * sin(tau * t / 8); f.value("φ", "°", lambda t: degrees(q(t)), lambda t: 1); f.value("d", " mm", lambda t: r * q(t) * 100, lambda t: 1)
    def pose(t): g.matrix_world = Matrix.Translation((0, 0, H)) @ UP @ Matrix.Rotation(-pi / 2 + q(t), 4, "Z"); k.matrix_world = Matrix.Translation((r * q(t), 0, Z)) @ UP
    return pose
