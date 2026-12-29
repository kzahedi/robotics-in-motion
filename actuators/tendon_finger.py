"""Finger with a tendon: the motor sits in the forearm and winds up a cord that runs through the wrist to the fingertip. One cord bends three joints, so the finger wraps itself around things. Springs open it. A worn cord gets longer: the motor turns, and at first nothing happens.
Calculated: the length of the cord between its guides, and in each joint the balance between the cord's pull, the spring and the ball. 1 unit is 55 mm."""
from math import atan, cos, degrees, hypot, pi, radians, sin
import numpy as np
from mathutils import Matrix, Vector
from motion.hand import ball, chain, part, put, touch
from motion.light import BLUE, Wire, ease, glow
from motion.panel import number, row

MM = 55.; LEN = (.78, .52, .42); H = 1.15; GUIDE, HIGH = (.19, .16, .14), (.17, .155, .14); SPRING = (.075, .052, .036); MOST = (radians(80), radians(95), radians(65)); BALL = (.56, .53, .33); SPOOL = 8.; END = 22.; SLACK = 8.      # SPRING: newton metres per radian; SPOOL, SLACK: mm
rho = [hypot(g, h) for g, h in zip(GUIDE, HIGH)]; al = [atan(h / g) for g, h in zip(GUIDE, HIGH)]
short = lambda i, a: 2 * (GUIDE[i] - rho[i] * cos(al[i] + a / 2)) * MM      # mm of cord that joint i takes
def bend(i, F, limit):
    lo, hi = 0., limit
    if F * rho[i] * sin(al[i] + hi / 2) * MM / 1000 >= SPRING[i] * hi: return hi
    for _ in range(24): m = (lo + hi) / 2; lo, hi = (m, hi) if F * rho[i] * sin(al[i] + m / 2) * MM / 1000 > SPRING[i] * m + .012 else (lo, m)      # .012: the springs are a little tight from the start
    return lo
def finger(F, there):
    A = []
    for i in range(3): A.append(bend(i, F, touch(i, A, LEN, BALL, MOST[i]) if there else MOST[i]))
    return A
def table(there, top):
    F = np.concatenate([[0], np.geomspace(.5, top, 220)]); A = np.array([finger(q, there) for q in F]); return F, A, np.array([sum(short(i, a[i]) for i in range(3)) for a in A]) + F / 14.      # the cord itself stretches 1 mm per 14 N
FREE, HOLD = table(False, 24.), table(True, 45.)
def state(x, there):
    F, A, X = HOLD if there else FREE; x = max(0., x); return float(np.interp(x, X, F)), [float(np.interp(x, X, A[:, i])) for i in range(3)]
FULL, GRIP = float(np.interp(17., FREE[0], FREE[2])), HOLD[2][-1]; move = lambda t, a, b, c, d: ease((t - a) / (b - a)) - ease((t - c) / (d - c))
wind = lambda t: FULL * move(t, .8, 3.8, 4.3, 6.3) + GRIP * move(t, 7.9, 10.6, 12.4, 14.2) + FULL * move(t, 15.6, 18.4, 19.4, 21.2)      # mm on the spool
worn = lambda t: 14.9 < t < 21.45; loose = lambda t: SLACK * (ease((t - 14.6) / .5) - ease((t - 21.3) / .5)); there = lambda t: 7. < t < 14.6; hang = lambda t: 2.7 * (1 - ease((t - 5.9) / 1.6) + ease((t - 13.9) / 1.4))
def now(t): return state(wind(t) - loose(t), there(t))

def build(f):
    f.seconds = END; Z = lambda x, z: (x, 0, H + z); steel, dark = f.STILL, f.material("dark", (.03, .032, .04), .2, .45)
    f.done(f.box((4.5, 1.0, .1), (-.55, 0, .05)), steel, .03)
    for x in (-2.35, -.62): f.done(f.box((.16, .34, H - .2), (x, 0, (H - .2) / 2 + .05)), steel, .015)
    f.done(f.box((1.35, .52, .12), (-2.05, 0, H - .16)), steel, .02); f.done(f.box((.86, .56, .20), (-.56, 0, H - .06)), steel, .03); f.done(f.cylinder(.13, .5, (-1.18, 0, H - .06), "y"), f.PIN, .01); f.done(f.box((.30, .20, .1), (-1.32, 0, H - .10)), steel, .01); f.done(f.box((.24, .2, .1), (-1.05, 0, H - .06)), steel, .01)      # forearm, palm, wrist
    for s in (1, -1): f.done(f.box((.26, .06, .20), (-.05, s * .17, H)), steel, .01)
    f.done(f.cylinder(.27, .34, (-2.35, .30, H + .17), "y"), dark, .02); f.done(f.box((.4, .3, .1), (-2.35, .28, H - .07)), steel, .01)
    spool = f.group(f.done(f.join(f.cylinder(SPOOL / MM, .16, (0, 0, 0), "y"), f.cylinder(.22, .025, (0, -.08, 0), "y"), f.cylinder(.22, .025, (0, .08, 0), "y")), f.MOVES, .006), f.done(f.box((.13, .02, .04), (.12, -.10, 0)), f.PIN, .004), f.done(f.cylinder(.045, .34, (0, -.02, 0), "y"), f.PIN, .005)); top = H + HIGH[0]; sz = top - SPOOL / MM
    parts = [f.group(*part(f, LEN[0], f.DRIVEN), *[f.done(f.box((.05, .10, HIGH[i] + .03), (x, 0, HIGH[i] / 2 + .015)), f.PIN, .008) for i, x in ((0, GUIDE[0]), (1, LEN[0] - GUIDE[1]))]), f.group(*part(f, LEN[1], f.DRIVEN, .235), *[f.done(f.box((.05, .10, HIGH[i] + .03), (x, 0, HIGH[i] / 2 + .015)), f.PIN, .008) for i, x in ((1, GUIDE[1]), (2, LEN[1] - GUIDE[2]))]), f.group(*part(f, LEN[2], f.DRIVEN, .21, True), f.done(f.box((.05, .10, HIGH[2] + .03), (GUIDE[2], 0, HIGH[2] / 2 + .015)), f.PIN, .008))]
    f.done(f.box((.05, .10, HIGH[0] + .02), (-GUIDE[0], 0, H + HIGH[0] / 2 + .01)), f.PIN, .008); f.done(f.box((.05, .10, .28), (-1.18, 0, H + .05)), f.PIN, .008)
    cord = Wire(f, 60, glow(f, BLUE, 2.6)[0], .017); thing = ball(f, BALL, H)
    f.stage((-.35, 0, 1.42), 1.45, high=14, side=-76, floor=3000); f.heading("Tendon-driven|finger", "the motor sits in the forearm", "one tendon bends three joints,|springs open them again")
    late = lambda t: worn(t) and wind(t) > 1. and sum(now(t)[1]) < radians(3)
    row(f, ["motor"], [lambda t: number(degrees(wind(t) / SPOOL), "°")], lambda t: 1, column=290); row(f, ["finger"], [lambda t: number(degrees(sum(now(t)[1])), "°") + (" (all joints)" if not worn(t) else "")], lambda t: 2 if late(t) else 1, column=290)
    row(f, ["tension"], [lambda t: number(now(t)[0], " N")], lambda t: 2 if late(t) else 1, column=290); row(f, ["tendon"], [lambda t: ("worn, slack" if now(t)[0] < .5 else "worn, 8 mm longer") if worn(t) else "tight"], lambda t: 2 if worn(t) else 1, column=290)
    def pose(t):
        F, A = now(t); J, tip = chain(A, LEN)
        for g, j in zip(parts, J): put(g, j, H)
        spool.matrix_world = Matrix.Translation((-2.35, 0, sz)) @ Matrix.Rotation(-wind(t) / SPOOL, 4, "Y"); h = hang(t); thing.matrix_world = Matrix.Translation((0, 0, h)); [setattr(o, "hide_render", h > 2.69) for o in thing.children]
        s = max(0., loose(t) - wind(t)) / MM; q = lambda i, x, z: (lambda p: (J[i][0] + p[0], J[i][1] + p[1]))((x * cos(J[i][2]) - z * sin(J[i][2]), x * sin(J[i][2]) + z * cos(J[i][2])))
        K = [(-2.35, HIGH[0]), (-1.18, HIGH[0]), (-GUIDE[0], HIGH[0]), q(0, GUIDE[0], HIGH[0]), q(0, LEN[0] - GUIDE[1], HIGH[1]), q(1, GUIDE[1], HIGH[1]), q(1, LEN[1] - GUIDE[2], HIGH[2]), q(2, GUIDE[2], HIGH[2])]; P = []
        for k, (a, b) in enumerate(zip(K, K[1:])):
            n = 30 if k == 0 else 5 if k < 6 else 5; l = hypot(b[0] - a[0], b[1] - a[1]); sag = (3 / 8 * l * s) ** .5 if k == 0 else 0.      # a loose cord hangs between spool and wrist: a flat arc
            for u in np.linspace(0, 1, n, endpoint=False): P.append((a[0] + (b[0] - a[0]) * u, 0, H + a[1] + (b[1] - a[1]) * u - 4 * sag * u * (1 - u)))
        P.append((K[-1][0], 0, H + K[-1][1])); P += [P[-1]] * (60 - len(P)); cord.put(P[:60])
    return pose
