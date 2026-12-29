"""Why real gyroscope chips have two masses: they vibrate against each other. When the chip turns, one is pushed up and the other down; a bump pushes both the same way. The difference of the two is the turning, and the bump is gone.
Example values as in mems.py: 0.77 nanometres sideways at 55 degrees per second. The movement sideways is drawn much larger than it is."""
from math import cos, exp, pi, radians, sin, tau
import numpy as np
from mathutils import Matrix, Vector
from motion.light import BLUE, YELLOW, Wire, ease, glow
from motion.panel import Signal, number, row
from sensors.mems import Beam, H, Z

SHAKE, SLOW = .12, 23 / 18; PER_DEG = .77 / 55; DRAW = .14; XS = (-.78, .78); L = 18.; BUMPS = (8.6, 10.6, 15.2)      # the vibration and how often per second it is shown; nanometres sideways for one degree per second; units in the film for one nanometre; middle of the two masses; when the chip is hit
def swing(t, a, b, deg): u = (t - a) / (b - a); return deg * sin(tau * u) * ease(u * 4) * (1 - ease((u - .75) * 4)) if 0 < u < 1 else 0.
def turn(t): return swing(t, 1.4, 7.4, 34) + swing(t, 12.2, 17.4, 30)
def rate(t, h=.02): return (turn(t + h) - turn(t - h)) / 2 / h
def bump(t): return sum(.8 * exp(-(t - b) / .28) * sin(tau * 1.9 * (t - b)) for b in BUMPS if t > b)      # nanometres; both masses the same
def coriolis(t): return rate(t) * PER_DEG * cos(tau * SLOW * t)
def side(t, s): return -s * coriolis(t) + bump(t)      # s: 1 for the left mass, -1 for the right one
def difference(t): return (side(t, -1) - side(t, 1)) / 2
def build(f):
    f.seconds = L; chip = f.material("silicon", (.035, .06, .11), .5, .3); B = lambda sx, sy, x, y, m, b=.01, z=Z, h=H: f.done(f.box((sx, sy, h), (x, y, z)), m, b); post = lambda x, y: B(.14, .14, x, y, f.STILL, .012, (Z + H / 2 + .1) / 2, Z + H / 2 - .1)
    FX, FY = .50, .52; corner = [(s, r) for s in (-1, 1) for r in (-1, 1)]; base = [f.done(f.box((3.3, 2.1, .12), (0, 0, .06)), chip, .03)] + [post(x + s * FX, r * .93) for x in XS for s, r in corner]; out = [[Beam(f, f.PIN) for _ in corner] for _ in XS]; inn = [[Beam(f, f.PIN) for _ in corner] for _ in XS]
    all = f.group(*base, *[b.o for q in out + inn for b in q]); frames, masses = [], []
    for x, m in zip(XS, (f.MOVES, f.MOVES)):
        frames.append(f.group(*[B(2 * FX, .08, x, s * FY, f.DRIVEN) for s in (-1, 1)], *[B(.08, 2 * FY + .08, x + s * FX, 0, f.DRIVEN) for s in (-1, 1)])); masses.append(f.group(B(.64, .5, x, 0, m, .015), *[B(.07, .08, x, s * .28, m) for s in (-1, 1)]))
    for g in frames + masses: g.parent = all
    n = 40; trail = [Wire(f, n, glow(f, c, 4)[0], .012) for c in (BLUE, YELLOW)]; dot = [f.done(f.ball(.036), glow(f, (1, 1, 1), 3)[0], 0) for _ in XS]
    for o in [w.o for w in trail] + dot: o.parent = all; o.visible_shadow = False
    f.stage((0, 0, .12), 1.2, high=50, side=-76); f.heading("Two|masses", "one up, one down: turning", "a bump pushes both the same way,|and cancels out"); flash = lambda t: any(b <= t < b + 1. for b in BUMPS); A, C, D = (Signal(f, 260, c, 4) for c in (BLUE, YELLOW, (1, 1, 1)))
    row(f, ("turning",), (lambda t: number(rate(t), "°/s"),), lambda t: 1, column=290); row(f, ("bump",), (lambda t: "yes" if flash(t) else "no",), lambda t: 2 if flash(t) else 0, column=290); f.word(596, 975, "left, right", 27, f.L["words"]); f.word(596, 1049, "difference", 27, f.L["words"])
    def pose(t):
        k = bump(t); all.matrix_world = Matrix.Translation((0, -.13 * k, 0)) @ Matrix.Rotation(radians(turn(t)), 4, "Z"); sx = SHAKE * sin(tau * SLOW * t)
        for i, (x, s) in enumerate(zip(XS, (1, -1))):
            dx, dy = s * sx, side(t, s) * DRAW; frames[i].matrix_local = Matrix.Translation((dx, 0, 0)); masses[i].matrix_local = Matrix.Translation((dx, dy, 0))
            for b, (q, r) in zip(out[i], corner): b.put((x + q * FX + dx, r * (FY + .04)), (x + q * FX, r * .87), 1)
            for b, (q, r) in zip(inn[i], corner): b.put((x + dx, r * .33 + dy), (x + dx + q * (FX - .03), r * .33), 0)
            P = [(x + s * SHAKE * sin(tau * SLOW * u), side(u, s) * DRAW, Z + H / 2 + .02) for u in np.linspace(t - .8, t, n)]; trail[i].put(P); dot[i].matrix_local = Matrix.Translation((x + dx, dy, Z + H / 2 + .03))
        T = np.linspace(t - 4, t, 260); X = np.linspace(96, 570, 260); y = lambda fn: np.array([fn(q % L) for q in T]); A.put(X, 966 - 27 * y(lambda q: side(q, 1))); C.put(X, 966 - 27 * y(lambda q: side(q, -1))); D.put(X, 1040 - 27 * y(difference))
    return pose
