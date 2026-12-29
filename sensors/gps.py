"""Satellite positioning: the time of each signal gives the distance to a satellite, so the receiver is somewhere on a ring; where the rings meet is its place. Between houses a signal can arrive over a wall: the detour makes one ring too large, and the place is wrong.
One unit in the film is 20 metres on the ground. The satellites are drawn much nearer than they are; the clock of the receiver, for which a fourth satellite is needed, is left out."""
from math import cos, pi, sin, tau
import numpy as np
from mathutils import Matrix, Vector
from motion.light import BLUE, GREEN, ORANGE, PINK, YELLOW, Dots, Ray, Wire, ease, glow
from motion.panel import number, row

METRE = 20.; ME = np.array([.25, -.1, .16]); SATS = np.array([(-1.0, 1.65, 2.35), (1.75, 1.25, 2.1), (1.55, -1.45, 1.75)]); COLOURS = (BLUE, YELLOW, PINK)
BLOCK, MIRROR = (1.05, .42, .5, .75, 1.25), (-.75, .4, .3, .9, 1.25)      # houses: x, y, width, depth, height. The first is in the way of satellite 2, the second sends its signal on
WALL = MIRROR[0] + MIRROR[2] / 2; IMAGE = SATS[1] * (-1, 1, 1) + (2 * WALL, 0, 0); K = (WALL - ME[0]) / (IMAGE[0] - ME[0]); BOUNCE = ME + (IMAGE - ME) * K
DIRECT = np.linalg.norm(SATS - ME, axis=1); LONGER = DIRECT.copy(); LONGER[1] = np.linalg.norm(IMAGE - ME)
def place(ways):
    """The place on the ground that fits the three distances best."""
    p = ME[:2].copy()
    for _ in range(40): d = np.column_stack([np.tile(p, (3, 1)), np.full(3, ME[2])]) - SATS; r = np.linalg.norm(d, axis=1); p = p - np.linalg.lstsq(d[:, :2] / r[:, None], r - ways, rcond=None)[0]
    return p
WAYS = DIRECT, LONGER
GHOST = place(WAYS[1]); DETOUR = (WAYS[1] - DIRECT)[1] * METRE; ERROR = np.hypot(*(GHOST - ME[:2])) * METRE; START = (1., 2.2, 3.4), (9.6, 10.6, 11.6)
def build(f):
    f.seconds = 18.; grid = f.material("street", (.10, .11, .13), 0, .7); f.done(f.box((4.3, 3.6, .04), (0, 0, 0)), grid, .02)
    for (x, y, z), c in zip(SATS, COLOURS):
        g = f.group(f.done(f.box((.2, .2, .22)), f.STILL, .02), *[f.done(f.box((.34, .16, .015), (s * .29, 0, 0)), f.material("panel", (.03, .08, .25), .4, .3), .003) for s in (-1, 1)], f.done(f.ball(.06, (0, 0, -.14)), glow(f, c, 4)[0], 0)); g.matrix_world = Matrix.Translation((x, y, z)) @ Matrix.Rotation(.5, 4, "Z")
    car = f.group(f.done(f.box((.34, .22, .09), (0, 0, .085)), f.MOVES, .02), *[f.done(f.cylinder(.055, .04, (x, y, .055), "y"), f.LINE, .006) for x in (-.1, .1) for y in (-.13, .13)], f.done(f.cylinder(.05, .04, (0, 0, .15)), f.PIN, .006)); car.matrix_world = Matrix.Translation((ME[0], ME[1], .02))
    houses = [f.group(f.done(f.box((w, d, h), (0, 0, h / 2)), f.STILL, .02), *[f.done(f.box((w * .16, .02, .11), (w * (i - 1) * .3, -d / 2 - .002, .2 + .27 * j)), f.LINE, .003) for i in range(3) for j in range(4)]) for x, y, w, d, h in (BLOCK, MIRROR)]
    ring = [Wire(f, 160, glow(f, c, 3)[0], .013, True) for c in COLOURS]; ray = [Ray(f, glow(f, c, 1.5, .55)[0], .008) for c in COLOURS]; ray2 = Ray(f, glow(f, COLOURS[1], 1.5, .55)[0], .008); ball = [Dots(f, 1, glow(f, c, 6)[0], .055, 3) for c in COLOURS]; good, bad = Dots(f, 1, glow(f, (1, 1, 1), 4)[0], .07, 3), Dots(f, 1, glow(f, ORANGE, 5)[0], .09, 3); gap = Ray(f, glow(f, ORANGE, 4)[0], .016)
    f.stage((.1, 0, .95), 1.36, high=33, side=-74); f.heading("GPS", "distance to satellites = place", "each distance is a ring,|the rings meet at the receiver")
    case = lambda t: 0 if t < 8.4 else 1; FLY = 1.1; got = lambda t: sum(START[case(t)][i] + FLY <= t for i in range(3)) if clear(t) > .5 else 0; clear = lambda t: 1 - ease((t - 7.4) / .5) if t < 8.4 else 1 - ease((t - 16.6) / .5)
    row(f, ("satellites",), (lambda t: f"{got(t)}",), lambda t: int(got(t) > 0), column=330); row(f, ("detour",), (lambda t: "0 m" if got(t) and not case(t) else number(DETOUR, " m") if case(t) and got(t) >= 2 else "...",), lambda t: 0 if not got(t) or (case(t) and got(t) < 2) else 1 + case(t), column=330); row(f, ("error",), (lambda t: "..." if got(t) < 3 else number(ERROR if case(t) else 0, " m"),), lambda t: 0 if got(t) < 3 else 1 + case(t), column=330)
    A = np.linspace(0, tau, 160, endpoint=False)
    def pose(t):
        i = case(t); up = ease((t - 8.4) / .8) * (1 - ease((t - 17.1) / .8)); k = clear(t)
        for g, (x, y, w, d, h) in zip(houses, (BLOCK, MIRROR)): g.matrix_world = Matrix.Translation((x, y, .02 - (h + .1) * (1 - up))); [setattr(o, "hide_render", up < .01) for o in g.children]
        ray2.hide(); gap.hide()
        for n in range(3):
            u = (t - START[i][n]) / FLY; s, m = SATS[n], ME; q = m; bent = i == 1 and n == 1
            if u <= 0 or k < .02: ring[n].hide(); ray[n].hide(); ball[n].put([s], 0); continue
            if bent:
                a, b = np.linalg.norm(BOUNCE - s), np.linalg.norm(m - BOUNCE); w = min(1., u) * (a + b); q = s + (BOUNCE - s) * min(1, w / a) if w < a else BOUNCE + (m - BOUNCE) * (w - a) / b; ray[n].put(s, q if w < a else BOUNCE)
                if w > a: ray2.put(BOUNCE, q)
            else: q = s + (m - s) * min(1., u); ray[n].put(s, q)
            ball[n].put([q], float(u < 1)); r = np.sqrt(max(WAYS[i][n] ** 2 - (s[2] - m[2]) ** 2, 0)) * ease((u - 1) / .5); P = np.stack([s[0] + r * np.cos(A), s[1] + r * np.sin(A), 0 * A + .035], 1); P[:, 2] = np.where((np.abs(P[:, 0]) < 2.13) & (np.abs(P[:, 1]) < 1.78), .035, -.3)      # nothing beside the street
            if u > 1: ring[n].put(P); ring[n].c.bevel_depth = .013 * k
            else: ring[n].hide()
        done = ease((t - START[i][2] - FLY - .5) / .4) * k; good.put([ME + (0, 0, .1)], done * (i == 0)); g = Vector((*GHOST, .1)); bad.put([g], done * (i == 1))
        if i and done > .05: gap.put((ME[0], ME[1], .05), (g.x, g.y, .05))
    return pose
if __name__ == "__main__": print("detour", DETOUR, "error", ERROR, "bounce", BOUNCE, "ghost", GHOST)
