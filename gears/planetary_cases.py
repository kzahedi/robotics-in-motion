"""Planetary gear: one gear, three ratios. Each time another part is held: ring, carrier, sun."""
from math import cos, pi, sin, tau
import bpy
from mathutils import Matrix
from motion.cases import Cases, cradle
from motion.gears import gear, ring

def build(f):
    k = Cases(f, [(8, 5), (8, 5), (8, 5)]); m, s, p, r = .1, 12, 12, 36; d = (s + p) * m / 2; H = 2.42; C = Matrix.Translation((0, 0, H)) @ Matrix.Rotation(pi / 2, 4, "X"); turn = cradle(f, H, 2.12); Z = .31
    SUN, CARRIER, RING = k.part("sun", ("drives", "drives", "held")), k.part("carrier", ("driven", "held", "driven")), k.part("ring", ("held", "driven", "drives"))
    R = f.group(ring(f, r, m, .38, 2.12, RING), *[f.done(f.cylinder(.05, .02, (1.98 * cos(tau * (i + .5) / 6), 1.98 * sin(tau * (i + .5) / 6), .195)), f.PIN, 0) for i in range(6)])
    sun = f.group(*gear(f, s, m, .38, .1, SUN), f.done(f.cylinder(.1, .75, (0, 0, -.225)), f.PIN)); planets = [f.group(*gear(f, p, m, .38, .13, f.DRIVEN)) for _ in range(3)]
    at = [(d * cos(tau * i / 3), d * sin(tau * i / 3)) for i in range(3)]; arms = [f.box((d, .17, .09), (d / 2, 0, Z)) for _ in range(3)]; bpy.context.view_layer.update()
    for i, o in enumerate(arms): o.matrix_world = Matrix.Rotation(tau * i / 3, 4, "Z") @ o.matrix_world
    carrier = f.group(f.done(f.join(f.cylinder(.24, .09, (0, 0, Z)), *arms, *[f.cylinder(.21, .09, (*q, Z)) for q in at]), CARRIER, .01), *[f.done(f.cylinder(.125, .62, (*q, .08)), f.PIN) for q in at])
    arc = lambda y, r, a, b: f.arc((0, y, H), (1, 0, 0), (0, 0, 1), r, a, b, both=False)[0]
    k.only(0, arc(-.45, .42, 200, -60) + arc(-.52, 1.2, 100, 30)); k.only(1, arc(-.45, .42, 200, -60) + arc(-.3, 2.38, 65, 125)); k.only(2, arc(-.3, 2.38, 125, 65) + arc(-.52, 1.2, 100, 30))
    f.stage((0, 0, 2.36), 1.7, high=10, side=-76, floor=3000)
    k.words("Planetary|gear", [("4 : 1", "ring held, sun drives:|carrier turns slowly", [("sun", "24 rpm"), ("carrier", "6 rpm"), ("ring", "held")]), ("3 : 1, backwards", "carrier held, sun drives:|ring turns the other way", [("sun", "24 rpm"), ("carrier", "held"), ("ring", "\u22128 rpm")]), ("1.33 : 1", "sun held, ring drives:|carrier follows", [("sun", "held"), ("carrier", "6 rpm"), ("ring", "8 rpm")])])
    def pose(t):
        a, b, c = k.done(t); S, R_, K = (-tau * x for x in (2 * a + 2 * b, -2 / 3 * b + 2 / 3 * c, a / 2 + c / 2))      # turns of sun, ring and carrier: sun + 3 ring = 4 carrier
        sun.matrix_world = C @ Matrix.Rotation(S, 4, "Z"); carrier.matrix_world = C @ Matrix.Rotation(K, 4, "Z"); R.matrix_world = C @ Matrix.Rotation(pi / r + R_, 4, "Z"); turn(R_)
        for i, o in enumerate(planets): q = tau * i / 3; o.matrix_world = C @ Matrix.Translation((d * cos(q + K), d * sin(q + K), 0)) @ Matrix.Rotation(q + pi + pi / p + 3 * R_ - 2 * K, 4, "Z")
    return pose
