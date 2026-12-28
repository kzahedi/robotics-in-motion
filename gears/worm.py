"""Worm gear: one turn of the worm moves the wheel by one tooth. The thread is so flat (5.7 degrees) that friction stops the wheel from turning the worm."""
from math import pi, tau
from mathutils import Matrix
from motion.gears import worm, worm_wheel
from motion.teeth import Worm

def build(f):
    f.seconds = 10; w = Worm(.075, 36, .375); UP = Matrix.Rotation(pi / 2, 4, "X"); H = 1.75; r = w.m * w.z / 2; Z = H + w.distance; T = 6      # turns of the worm in one round; the wheel has 6 holes, so it looks the same again
    f.done(f.box((3.6, 1.1, .16), (0, .2, .08)), f.STILL, .03); f.done(f.join(f.box((.42, .16, H), (0, .46, H / 2)), f.cylinder(.21, .16, (0, .46, H), "y")), f.STILL, .02); f.done(f.cylinder(.13, 1.0, (0, .04, H), "y"), f.PIN)
    for x in (-1.2, 1.2): f.done(f.cut(f.join(f.box((.2, .16, Z + .25), (x, .6, (Z + .25) / 2)), f.box((.2, .9, .5), (x, .23, Z))), f.cylinder(.155, 1, (x, 0, Z), "x")), f.STILL, .02)
    s = f.group(worm(f, w, 1.75, f.MOVES), f.done(f.cylinder(.15, 3.0, (0, 0, 0), "x"), f.PIN), f.done(f.box((.05, .12, .05), (1.5, .09, 0)), f.MOVES, .01)); g = f.group(worm_wheel(f, w, .42, .135, f.DRIVEN, 6))
    f.arc((1.62, 0, Z), (0, 1, 0), (0, 0, 1), .4, -170, 80, both=False); f.arc((0, -.3, H), (1, 0, 0), (0, 0, 1), r + .32, -35, 25, both=False)
    f.stage((.1, 0, 2.0), 1.62, high=14, side=-66, floor=3000); f.heading("Worm|gear", "36 : 1", "friction normally stops the|wheel from turning the worm"); f.value("n₁", " rpm", lambda t: 36, lambda t: 1); f.value("n₂", " rpm", lambda t: 1, lambda t: 1)
    def pose(t): q = tau * T * t / 10; s.matrix_world = Matrix.Translation((0, 0, Z)) @ Matrix.Rotation(q, 4, "X"); g.matrix_world = Matrix.Translation((0, 0, H)) @ UP @ Matrix.Rotation(q / w.z, 4, "Z")
    return pose
