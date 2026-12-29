"""Stereo: two cameras see the same point in slightly different places; the nearer, the larger the shift. Z = f b / shift.
On a plain wall every place looks the same, so there is nothing to match, until the wall has a pattern."""
from math import radians, sin, tau
import numpy as np
from mathutils import Matrix, Vector
from motion.light import BLUE, ORANGE, YELLOW, Dots, Ray, ease, glow, line
from motion.panel import Picture, Signal

F, B, HIGH = 600, .6, .85; L, R = (Vector((-1.7, s * B / 2, HIGH)) for s in (1, -1))      # focal length in pixels, distance of the cameras in metres, their height
A, WALL = .3, 2.6; EDGES = [(i, j) for i in range(8) for j in range(i) if bin(i ^ j).count("1") == 1]; CUBE, PLAIN, PATTERN, END = 8.4, 9.6, 13.8, 17.1      # half the edge of the cube, distance of the wall; when what happens
X, Y, K = 326, 930, .62      # the picture beside the model: its middle and its scale
def seen(c, p): z = p.x - c.x; return F * (p.y - c.y) / z, F * (p.z - c.z) / z      # to the left and up, in pixels
def far(t): return 3.3 - 1.4 * ease((t - 2.4) / 2.) + 1.4 * ease((t - 6.) / 1.8)
def build(f):
    f.seconds = 18.; blue, yellow = glow(f, BLUE, 4)[0], glow(f, YELLOW, 4)[0]; orange = glow(f, ORANGE, 4)[0]
    for c, m in ((L, blue), (R, yellow)): f.done(f.box((.3, .26, .26), c - Vector((.17, 0, 0))), f.MOVES, .03); f.done(f.cylinder(.085, .06, c - Vector((.01, 0, 0)), "x"), f.LINE, .008); f.done(f.box((.2, .2, .02), c + Vector((-.17, 0, .14))), m, .004)
    f.done(f.box((.12, .95, .06), (-1.87, 0, HIGH - .16)), f.STILL, .01); f.done(f.box((.1, .1, HIGH - .2), (-1.87, 0, (HIGH - .2) / 2)), f.STILL, .01); f.done(f.box((.6, .8, .06), (-1.87, 0, .03)), f.STILL, .015)
    white = f.material("plain", (.82, .82, .80), 0, .9); wall = f.done(f.box((.1, 2.7, 1.8), (.05, 0, .9)), white, .01); rng = np.random.default_rng(4); S = []
    while len(S) < 34:
        q = rng.uniform((-1.2, .15), (1.2, 1.65))
        if all(np.hypot(*(q - w)) > .2 for w in S): S.append(q)
    S = np.array(S); n0 = int(np.argmin(np.hypot(S[:, 0] - .1, S[:, 1] - .95))); spots = Dots(f, len(S), f.LINE, .06, 3); spots.o.parent = wall; spots.o.scale = (.06, 1, 1)
    ball, best = Dots(f, 8, glow(f, (1, 1, 1), 1.6)[0], .035, 3), Dots(f, 1, glow(f, ORANGE, 4)[0], .06, 3); edge = [Ray(f, f.PIN, .014) for _ in EDGES]; go, come, lost = Ray(f, blue, .011), Ray(f, yellow, .011), Ray(f, orange, .011); mark = Dots(f, 1, glow(f, (1, 1, 1), 3)[0], .045, 3); ask = Dots(f, 1, orange, .045, 3)
    turn = Matrix.Rotation(radians(28), 3, "Z"); C = [turn @ Vector([A * (1 if i >> k & 1 else -1) for k in range(3)]) for i in range(8)]; top = min((i for i in range(8) if C[i].z > 0), key=lambda i: C[i].x)
    f.stage((0, 0, .7), 1.3, high=24, side=-122); f.heading("Stereo", "depth = f · b / shift", "two cameras, two pictures:|the nearer, the larger the shift")
    corner = lambda t: L.lerp(R, .5) + Vector((far(t), 0, 0)) + C[top]; W = Vector((L.x + WALL, S[n0][0], S[n0][1])); part = lambda t: 0 if t < CUBE or t > 17.4 else 1 if PLAIN <= t < PATTERN + .5 else 2 if PATTERN + .5 <= t < END else 3
    p = lambda t: corner(t) if part(t) == 0 else W; shift = lambda t: seen(R, p(t))[0] - seen(L, p(t))[0]; ok = lambda t: part(t) in (0, 2) and t < 17.5
    line(f, "shift", lambda t: f"{shift(t):.0f} px" if ok(t) else "?" if part(t) == 1 else "...", lambda t: 1 if ok(t) else 2 if part(t) == 1 else 0, 230); line(f, "depth", lambda t: f"{F * B / shift(t):.2f} m" if ok(t) else "no match" if part(t) == 1 else "...", lambda t: 1 if ok(t) else 2 if part(t) == 1 else 0, 230)
    paper = Picture(f, 2, 1.); paper.o.location.z = -.004; pic = [[Signal(f, 2, c, 3, 1.4) for _ in EDGES] for c in (BLUE, YELLOW)]; pts = Picture(f, 18 + 2 * len(S), 1.6); pts.o.location.z = .002; bar = Signal(f, 2, (1, 1, 1), 5, 1.6); bar.o.location.z = .001; at = lambda u, v: (X - u * K, Y - v * K); inside = lambda q: abs(q[0] - X) < 222 and abs(q[1] - Y) < 108
    def pose(t):
        up = 1 - ease((t - CUBE) / .6) if t < 13 else ease((t - 17.4) / .6); w = ease((t - 9.) / .6) * (1 - ease((t - END) / .5)); drop = Vector((0, 0, -1.9 * (1 - up))); c = L.lerp(R, .5) + Vector((far(t), 0, 0)) + drop; P = [c + q for q in C]; i = part(t); k = ease((t - PATTERN) / .6) * (t < 17.7)
        ball.put(P, float(up > .01)); best.put([P[top]], float(up > .01))
        for e, (a, b) in zip(edge, EDGES): e.put(P[a], P[b]); e.o.hide_render = up < .01
        wall.matrix_world = Matrix.Translation((L.x + WALL, 0, -1.9 * (1 - w))) @ Matrix.Translation((.05, 0, .9)); wall.hide_render = w < .01; spots.put(np.stack([0 * S[:, 0] - .05 / .06, S[:, 0], S[:, 1] - .9], 1), k); spots.o.hide_render = w < .01 or k < .01
        [r.hide() for r in (go, come, lost)]; mark.put([W], 0.); ask.put([W], 0.); steady = up > .999 or i == 2; guess = Vector((W.x, W.y + .5 * sin(tau * (t - PLAIN) / 2.2), W.z))
        if steady: go.put(p(t), L); come.put(p(t), R)
        if i == 1: go.put(W, L); lost.put(guess, R); mark.put([W], 1.); ask.put([guess], 1.)
        if i == 2: mark.put([W - Vector((.03, 0, 0))], 1.)
        # the two pictures over each other
        paper.put([(X - 115, Y), (X + 115, Y)], 230, np.array((.012, .016, .024)) * (1 - w) + np.array((.42, .42, .41)) * w); Q, z, col = np.zeros((pts.n, 2)) + (X, Y), np.zeros(pts.n), np.ones((pts.n, 3)); dark = (.0, .12, .30), (.55, .22, .0)
        for s, (cam, colour) in enumerate(((L, BLUE), (R, YELLOW))):
            q = [at(*seen(cam, L.lerp(R, .5) + Vector((far(t), 0, 0)) + v)) for v in C]
            for g, (a, b) in zip(pic[s], EDGES): g.put(np.array([q[a][0], q[b][0]]), np.array([q[a][1], q[b][1]])); g.o.hide_render = up < .999
            if up > .999: Q[s * 9:s * 9 + 8] = q; z[s * 9:s * 9 + 8] = 8; z[s * 9 + top] = 16; col[s * 9:s * 9 + 8] = colour
            if w > .999:
                m = [at(*seen(cam, Vector((W.x, *v)))) for v in S]; j = 18 + s * len(S); Q[j:j + len(S)] = m; z[j:j + len(S)] = [11 * k * inside(v) for v in m]; col[j:j + len(S)] = dark[s]
                if i in (1, 2): Q[s * 9 + 8] = at(*seen(cam, guess if s and i == 1 else W)); z[s * 9 + 8] = 18; col[s * 9 + 8] = dark[0] if not s else (1., .16, .02) if i == 1 else dark[1]
        pts.put(Q, z, col); a, b = (at(*seen(cam, p(t))) for cam in (L, R)); bar.put(np.array([a[0], b[0]]), np.array([a[1], b[1]])); bar.o.hide_render = not steady
    return pose
