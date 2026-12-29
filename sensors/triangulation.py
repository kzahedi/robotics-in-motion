"""Triangulation: a laser makes a spot, and a camera beside it sees the spot under an angle. The nearer the wall, the farther the picture of the spot moves on the sensor. Far away it hardly moves, so the distance gets uncertain."""
import numpy as np
from mathutils import Matrix, Vector
from motion.light import BLUE, ORANGE, RED, YELLOW, Dots, Ray, ease, glow
from motion.panel import Picture, number, row

F, B, PIXEL = 1000., .10, .5      # focal length in pixels, distance between laser and lens in metres, how exactly the place of the spot is known
Z, LEFT, UNIT = .75, -1.65, 1.5; SIDE = .62      # height, place of the sensor; one metre is 1.5 units; laser and lens are drawn farther apart than they are
def far(t): return 2.2 - 1.75 * ease((t - .8) / 2.6) + 1.75 * ease((t - 6.2) / 2.8)
def shift(t): return F * B / far(t)
def error(t): return far(t) ** 2 / F / B * PIXEL * 100      # centimetres
def build(f):
    f.seconds = 13.; L, K = Vector((LEFT, SIDE / 2, Z)), Vector((LEFT, -SIDE / 2, Z)); BACK = .5
    f.done(f.box((.36, .22, .22), L - Vector((.2, 0, 0))), f.MOVES, .02); f.done(f.cylinder(.05, .05, L, "x"), f.LINE, .006); lens = f.done(f.cylinder(.13, .05, K, "x"), f.material("lens", (.35, .6, .75), .1, .1), .015); chip = f.done(f.box((.04, .5, .14), K + Vector((-BACK - .02, .17, 0))), f.LINE, .006)
    f.done(f.box((.95, 1.15, .06), (LEFT - .25, 0, Z - .2)), f.STILL, .02); f.done(f.box((.12, .12, Z - .2), (LEFT - .25, 0, (Z - .2) / 2)), f.STILL, .012); f.done(f.box((.6, .9, .06), (LEFT - .25, 0, .03)), f.STILL, .015)
    wall = f.group(f.done(f.box((.1, 1.5, 1.2), (.05, .1, .6)), f.STILL, .015), f.done(f.box((.45, 1.5, .06), (.1, .1, .03)), f.STILL, .012)); beam = Ray(f, glow(f, RED, 4)[0], .012); come, behind = Ray(f, glow(f, YELLOW, 3)[0], .010), Ray(f, glow(f, YELLOW, 3)[0], .010); spot, image = Dots(f, 1, glow(f, RED, 6)[0], .06, 3), Dots(f, 1, glow(f, YELLOW, 6)[0], .045, 3); doubt = Ray(f, glow(f, ORANGE, 3, .6)[0], .035)
    f.stage((-.1, 0, .5), 1.24, high=40, side=-100); f.heading("Triangulation", "distance = f · b / shift", "near: the spot moves a lot,|far: it hardly moves")
    row(f, ("true",), (lambda t: f"{far(t):.2f} m",), lambda t: 1, column=290); row(f, ("shift",), (lambda t: number(shift(t), " px"),), lambda t: 1, column=290); row(f, ("exact to",), (lambda t: "± " + (number(error(t), " cm", 1) if error(t) >= .95 else number(error(t) * 10, " mm")),), lambda t: 2 if error(t) > 1. else 1, column=290); n = 40; strip = Picture(f, n, 1.5)
    def pose(t):
        x = LEFT + far(t) * UNIT; wall.matrix_world = Matrix.Translation((x, 0, 0)); p = Vector((x - .01, SIDE / 2, Z)); beam.put(L, p); spot.put([p]); come.put(p, K); y = SIDE / (x - LEFT) * BACK; q = K + Vector((-BACK, -y, 0)); q = Vector((q.x, K.y - y, Z)); behind.put(K, q); image.put([q]); e = max(error(t) / 100 * UNIT, .004); doubt.put(p + Vector((-e, 0, 0)), p + Vector((e, 0, 0))); chip.location.y = K.y - .19
        i = np.arange(n); s = np.exp(-((i * 6.2 - shift(t)) / 6.) ** 2); strip.put(np.stack([102 + i * 12., 0 * i + 960.], 1), 11., np.array((.03, .05, .08)) + s[:, None] * np.array((1., .62, .05)))
    return pose
