"""Finger with a screw: a small motor in the hand turns a screw, the nut pushes a rod, and a crossed bar makes the second joint follow the first. Strong, and the screw holds without current. But the joints cannot move alone: if the first part is blocked, the whole finger stops.
Calculated: the angles follow from the lengths of the rod and the bar. 1 unit is 55 mm."""
from math import cos, degrees, hypot, pi, radians, sin, tau
import numpy as np
from mathutils import Matrix, Vector
from motion.hand import THICK, ball, chain, part, put, touch, turn
from motion.light import ease
from motion.panel import number, row

MM = 55.; LEN = (.80, .74); H = 1.25; END = 20.; LOW = -.33; ARM = (.03, -.33); ROD = .62; Q, S = (0., .14), (-.06, -.12); PITCH = 1.; BALL = (.40, .58, .34)      # Q: where the bar is held in the palm; S: where it holds the second part
def second(a):
    """Angle of the second joint when the first one has the angle a: the bar keeps its length."""
    j = LEN[0] * cos(a), LEN[0] * sin(a); lo, hi = -.6, 2.6; err = lambda b: hypot(j[0] + turn(S, a + b)[0] - Q[0], j[1] + turn(S, a + b)[1] - Q[1]) - BAR; B = np.linspace(-.4, 2.4, 400); E = np.array([err(b) for b in B]); k = np.flatnonzero(np.sign(E[1:]) != np.sign(E[:-1])); k = k[np.argmin(np.abs(B[k] - 1.1 * a))]; lo, hi = B[k], B[k + 1]; s = np.sign(E[k])
    for _ in range(24): m = (lo + hi) / 2; lo, hi = (m, hi) if np.sign(err(m)) == s else (lo, m)
    return (lo + hi) / 2
BAR = hypot(LEN[0] + S[0] - Q[0], S[1] - Q[1])
nut = lambda a: turn(ARM, a)[0] - (ROD ** 2 - (turn(ARM, a)[1] - LOW) ** 2) ** .5
A = np.linspace(0, radians(76), 160); B = np.array([second(a) for a in A]); N = np.array([nut(a) for a in A]); follow = lambda a: float(np.interp(a, A, B))
def stop():
    for a in A:
        J, _ = chain([a, follow(a)], LEN); from motion.hand import gap
        if min(gap(J[0], LEN[0], BALL), gap(J[1], LEN[1], BALL)) <= 0: return a
BLOCK = stop(); FULL = radians(74); print("blocked at", round(degrees(BLOCK)), "second", round(degrees(follow(BLOCK))), "full", round(degrees(follow(FULL))), "stroke mm", round((nut(FULL) - nut(0)) * MM, 1))
move = lambda t, a, b, c, d: ease((t - a) / (b - a)) - ease((t - c) / (d - c)); STROKE = (nut(FULL) - nut(0)) * MM; STOPS = (nut(BLOCK) - nut(0)) * MM
drive = lambda t: STROKE * move(t, .8, 4.4, 7.4, 10.2) + STOPS * move(t, 11.6, 13.2, 16.8, 18.6)      # mm that the nut has moved
hang = lambda t: 2.7 * (1 - ease((t - 9.8) / 1.5) + ease((t - 18.0) / 1.5)); first = lambda t: float(np.interp(drive(t) / MM + nut(0), N, A)); stuck = lambda t: 13.2 < t < 16.8

def build(f):
    f.seconds = END; from motion.gears import worm; from motion.teeth import Worm
    dark = f.material("dark", (.03, .032, .04), .2, .45); f.done(f.box((3.5, 1.0, .1), (-.25, 0, .05)), f.STILL, .03); f.done(f.box((.18, .4, H - .5), (-1.1, 0, (H - .5) / 2 + .05)), f.STILL, .015)
    f.done(f.box((1.75, .5, .08), (-.92, 0, H - .56)), f.STILL, .02)
    for s in (1, -1): f.done(f.box((.24, .055, .72), (-.06, s * .19, H - .24)), f.STILL, .012); f.done(f.box((.30, .055, .10), (-.0, s * .19, H + .12)), f.STILL, .01)
    f.done(f.cylinder(.19, .62, (-1.44, 0, H + LOW), "x"), dark, .02); f.done(f.box((.4, .3, .12), (-1.44, 0, H - .48)), f.STILL, .01); f.done(f.cylinder(.13, .12, (-1.08, 0, H + LOW), "x"), f.PIN, .01)
    w = Worm(.032, 20, .085); screw = f.group(worm(f, w, .72, f.MOVES), f.done(f.cylinder(.04, 1.0, (-.05, 0, 0), "x"), f.PIN, .004))
    slide = f.group(f.done(f.cut(f.box((.17, .30, .27), (0, 0, 0)), f.cylinder(.098, .5, (0, 0, 0), "x")), f.DRIVEN, .015))
    def bar(l, m, y, r=.045): return f.group(f.done(f.join(f.box((l, .045, 2 * r * .8), (l / 2, y, 0)), f.cylinder(r * 1.25, .045, (0, y, 0), "y"), f.cylinder(r * 1.25, .045, (l, y, 0), "y")), m, .008), *[f.done(f.cylinder(.026, .09, (x, y, 0), "y"), f.PIN, .004) for x in (0, l)])
    rod, link = bar(ROD, f.DRIVEN, -.185), bar(BAR, f.MOVES, -.245)
    p0 = f.group(*part(f, LEN[0], f.DRIVEN), f.done(f.join(f.box((.10, .05, abs(ARM[1])), (ARM[0], -.135, ARM[1] / 2)), f.cylinder(.055, .05, (ARM[0], -.135, ARM[1]), "y")), f.DRIVEN, .008)); p1 = f.group(*part(f, LEN[1], f.DRIVEN, .235, True), f.done(f.join(f.box((.09, .05, abs(S[1])), (S[0], -.15, S[1] / 2)), f.cylinder(.05, .10, (S[0], -.17, S[1]), "y")), f.DRIVEN, .008))
    f.done(f.cylinder(.05, .12, (Q[0], -.20, H + Q[1]), "y"), f.PIN, .006); thing = ball(f, BALL, H)
    f.stage((-.15, 0, 1.42), 1.4, high=12, side=-78, floor=3000); f.heading("Linkage-driven|finger", "lead screw + four-bar linkage", "the motor sits in the hand,|the linkage couples the joints")
    rest = lambda t: 4.4 < t < 7.4; bad = lambda t: 2 if stuck(t) else 1
    row(f, ["motor"], [lambda t: "stalled" if stuck(t) else "off (self-locking)" if rest(t) else number(drive(t) / PITCH, " turns", 1)], bad, column=340); row(f, ["MCP joint"], [lambda t: number(degrees(first(t)), "°")], bad, column=340); row(f, ["PIP joint"], [lambda t: number(degrees(follow(first(t))), "°") + (" (coupled)" if stuck(t) else "")], bad, column=340)
    def place(g, a, b): g.matrix_world = Matrix.Translation((a[0], 0, H + a[1])) @ Matrix.Rotation(-np.arctan2(b[1] - a[1], b[0] - a[0]), 4, "Y")
    def pose(t):
        a = first(t); b = follow(a); J, tip = chain([a, b], LEN); put(p0, J[0], H); put(p1, J[1], H); n = (nut(a), LOW)
        slide.matrix_world = Matrix.Translation((n[0], 0, H + LOW)); place(rod, n, turn(ARM, a)); s = turn(S, a + b); place(link, Q, (J[1][0] + s[0], J[1][1] + s[1]))
        screw.matrix_world = Matrix.Translation((-.62, 0, H + LOW)) @ Matrix.Rotation(-tau * drive(t) / PITCH * .32, 4, "X"); h = hang(t); thing.matrix_world = Matrix.Translation((0, 0, h)); [setattr(o, "hide_render", h > 2.69) for o in thing.children]
    return pose
