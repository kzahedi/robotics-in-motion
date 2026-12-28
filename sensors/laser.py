"""Laser distance sensor: a flash of light goes out and comes back. Light needs 6.67 nanoseconds for one metre and back. Shown about 170 million times slower."""
from mathutils import Matrix, Vector
from motion.light import BLUE, RED, YELLOW, Dots, Ray, ease, glow, line

LIGHT = 299792458.; METRE = 1.; WAY = 1.8; START, Z, LONG = -1.7, .62, .42      # in the film one metre is one unit, and light goes 1.8 units in a second
CASES = ((.6, 3.4), (6.6, 2.0)); B = lambda i: 2 * CASES[i][1] / WAY      # when the flash leaves, and the distance in metres
def build(f):
    f.seconds = 12.; x = lambda t: START + 3.4 - 1.4 * (ease((t - 6.) / .6) * (1 - ease((t - 11.2) / .7)))
    f.done(f.box((.55, .42, .36), (START - .3, 0, Z)), f.MOVES, .03); f.done(f.cylinder(.07, .06, (START, .1, Z), "x"), f.PIN, .008); f.done(f.cylinder(.1, .06, (START, -.09, Z), "x"), f.LINE, .008); f.done(f.box((.09, .09, Z - .18), (START - .3, 0, (Z - .18) / 2)), f.STILL, .01); f.done(f.box((.5, .5, .06), (START - .3, 0, .03)), f.STILL, .015)
    w = f.group(f.done(f.box((.12, 1.7, 1.25), (.06, 0, .625)), f.STILL, .02), f.done(f.box((.5, 1.7, .06), (.12, 0, .03)), f.STILL, .015)); out, back, path = Ray(f, glow(f, RED, 6)[0], .022), Ray(f, glow(f, YELLOW, 4)[0], .022), Ray(f, glow(f, RED, .8, .25)[0], .007); spot = Dots(f, 1, glow(f, RED, 6)[0], .06, 3)
    f.stage((0, 0, .4), 1.3, high=26, side=-62); f.heading("Laser|distance", "distance = speed x time / 2", "light goes out,|and comes back")
    case = lambda t: 1 if t >= CASES[1][0] else 0
    def ns(t): i = case(t); return min(max(0., t - CASES[i][0]), B(i)) * WAY / METRE / LIGHT * 1e9
    known = lambda t: CASES[case(t)][0] + B(case(t)) <= t < (6., 11.2)[case(t)]; live = lambda t: 1 if CASES[case(t)][0] <= t < (6., 11.2)[case(t)] else 0
    line(f, "t", lambda t: f"{ns(t):.1f} ns", live, 182); line(f, "d", lambda t: f"{ns(t) * 1e-9 * LIGHT / 2:.2f} m" if known(t) else "...", lambda t: int(known(t)), 182)
    def pose(t):
        w.matrix_world = Matrix.Translation((x(t), 0, 0)); i = case(t); t0, d = CASES[i]; s = (t - t0) * WAY; a, b = Vector((START, .1, Z)), Vector((START + d, 0, Z)); c = Vector((START, -.09, Z)); on = 0 < s < 2 * d + LONG
        if on: out.piece((a, b), s - LONG, s); back.piece((b, c), s - LONG - d, s - d); path.put(a, b)
        else: out.hide(); back.hide(); path.hide()
        spot.put([b], float(d < s < d + LONG))
    return pose
