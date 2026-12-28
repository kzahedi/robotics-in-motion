"""Autofocus with phase detection: the two halves of the lens make two pictures. Out of focus they are shifted; the shift tells which way and how far the lens has to go."""
import numpy as np
from mathutils import Matrix, Vector
from motion.light import BLUE, YELLOW, WHITE, Dots, Ray, ease, glass, glow, line
from motion.panel import Signal

XO, XS, Z, FL = -2.1, 1.3, 1.0, .75; T = XS - XO; SHARP = XO + (T + (T * T - 4 * T * FL) ** .5) / 2; A, B = -.34, .26; H = np.linspace(.09, .52, 5)      # thin lens: 1/f = 1/a + 1/b
def lens(t): return SHARP + A * (1 - ease((t - 2.6) / 1.2)) + B * ease((t - 6.2) / 1.) * (1 - ease((t - 8.6) / 1.)) + A * ease((t - 11.8) / 1.)
def picture(x): a = x - XO; return x + FL * a / (a - FL)      # where the rays meet
def at(h, x): return h * (1 - (XS - x) / (picture(x) - x))      # where a ray through the height h of the lens meets the sensor
def build(f):
    f.seconds = 13.; up, low = glow(f, BLUE, 3)[0], glow(f, YELLOW, 3)[0]; g = f.ball(1); g.scale = (.13, .62, .62); g = f.group(f.done(g, glass(f, (.5, .8, .95), .3), 0), f.done(f.cut(f.cylinder(.7, .16, (0, 0, 0), "x"), f.cylinder(.61, .3, (0, 0, 0), "x")), f.MOVES, .015), f.done(f.box((.12, .12, .26), (0, 0, -.82)), f.MOVES, .01))
    f.done(f.box((1.5, .3, .06), (SHARP, 0, .03)), f.STILL, .015); f.done(f.box((.06, 1.1, 1.1), (XS + .035, 0, Z)), f.material("chip", (.03, .06, .05), .2, .35), .01); f.done(f.box((.1, .12, .45), (XS + .07, 0, .22)), f.STILL, .01); f.done(f.box((.4, .8, .05), (XS + .07, 0, .025)), f.STILL, .012)
    Dots(f, 1, glow(f, WHITE, 5)[0], .07, 3).put([(XO, 0, Z)]); f.done(f.cylinder(.02, Z - .07, (XO, 0, (Z - .07) / 2)), f.STILL, 0); f.done(f.cylinder(.16, .04, (XO, 0, .02)), f.STILL, .01)
    R = [(s * h, Ray(f, m, .009), Ray(f, m, .009)) for s, m in ((1, up), (-1, low)) for h in H]; spots = [Dots(f, len(H), m, .03, 2) for m in (up, low)]
    f.stage((-.2, 0, .8), 1.22, high=13, side=-78); f.heading("Autofocus", "two halves of the lens, two pictures", "shift tells which way and how far:|no shift, and the picture is sharp"); shift = lambda t: float(at(H, lens(t)).mean() - at(-H, lens(t)).mean())
    line(f, "shift", lambda t: f"{shift(t) * 10:+.1f} mm".replace("-", "\u2212") if abs(shift(t)) > .005 else "0.0 mm", lambda t: 1, 230); line(f, "picture", lambda t: "sharp" if abs(shift(t)) < .01 else "blurred", lambda t: 1 if abs(shift(t)) < .01 else 2, 280); S = Signal(f, 220, BLUE, 5), Signal(f, 220, YELLOW, 5); u = np.linspace(-1, 1, 220)
    def pose(t):
        x = lens(t); g.matrix_world = Matrix.Translation((x, 0, Z))
        for h, a, b in R: p = Vector((x, 0, Z + h)); a.put((XO, 0, Z), p); b.put(p, (XS, 0, Z + at(h, x)))
        for q, s, sig in zip(spots, (1, -1), S):
            z = at(s * H, x); q.put([(XS - .01, 0, Z + v) for v in z]); w = .07 + z.std(); sig.put(96 + 260 * (1 + u), 1010 - (4 if s > 0 else 0) - 120 * np.exp(-((u * .5 - z.mean()) / w) ** 2 / 2) * (.07 / w) ** .5)
    return pose
