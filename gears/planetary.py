"""Planetary gear: sun drives, ring stands still, the carrier with three planets turns four times slower."""
from math import cos, pi, sin, tau
import bpy
from mathutils import Matrix
from motion.gears import gear, ring

def build(f):
    f.seconds = 10; m, s, p, r = .1, 12, 12, 36; d = (s + p) * m / 2; H = 2.35; UP = Matrix.Rotation(pi / 2, 4, "X"); C = Matrix.Translation((0, 0, H)) @ UP
    f.done(f.box((2.6, 1.0, .16), (0, .1, .08)), f.STILL, .03); f.done(f.box((1.1, .34, .5), (0, 0, .38)), f.STILL, .02); R = f.group(ring(f, r, m, .38, 2.12, f.STILL)); R.matrix_world = C @ Matrix.Rotation(pi / r, 4, "Z")
    sun = f.group(*gear(f, s, m, .38, .1, f.MOVES), f.done(f.cylinder(.1, .75, (0, 0, -.225)), f.PIN)); planets = [f.group(*gear(f, p, m, .38, .13, f.DRIVEN)) for _ in range(3)]
    at = [(d * cos(tau * k / 3), d * sin(tau * k / 3)) for k in range(3)]; Z = .31      # the carrier is in front, so that it can be seen
    arms = [f.box((d, .17, .09), (d / 2, 0, Z)) for _ in range(3)]
    bpy.context.view_layer.update()
    for k, o in enumerate(arms): o.matrix_world = Matrix.Rotation(tau * k / 3, 4, "Z") @ o.matrix_world
    carrier = f.group(f.done(f.join(f.cylinder(.24, .09, (0, 0, Z)), *arms, *[f.cylinder(.21, .09, (*q, Z)) for q in at]), f.DRIVEN, .01), *[f.done(f.cylinder(.125, .62, (*q, .08)), f.PIN) for q in at])
    f.arc((0, -.45, H), (1, 0, 0), (0, 0, 1), .42, 200, -60, both=False); f.arc((0, -.3, H), (1, 0, 0), (0, 0, 1), 2.38, 125, 65, both=False)
    f.stage((0, 0, 2.3), 1.68, high=10, side=-76, floor=3000); f.heading("Planetary|gear", "4 : 1", "sun drives, ring stands still,|carrier turns"); f.value("n₁", " rpm", lambda t: 24, lambda t: 1); f.value("n₂", " rpm", lambda t: 6, lambda t: 1)
    def pose(t):
        c = -tau * t / 10; sun.matrix_world = C @ Matrix.Rotation(4 * c, 4, "Z"); carrier.matrix_world = C @ Matrix.Rotation(c, 4, "Z")
        for k, o in enumerate(planets): a = tau * k / 3; o.matrix_world = C @ Matrix.Translation((d * cos(a + c), d * sin(a + c), 0)) @ Matrix.Rotation(a + pi + pi / p + c * (1 - r / p), 4, "Z")
    return pose
