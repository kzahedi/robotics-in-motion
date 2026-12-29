"""LIDAR in the rain: a drop near the scanner sends a little light back before the wall does. If the first echo counts, the drop becomes a wall; if the last echo counts, the wall is there again."""
from math import cos, pi, sin, tau
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, ORANGE, RED, Dots, Ray, ease, glow, hit, line, scanner
from motion.panel import Picture
from sensors.lidar_scan import box

Z, N, HIGH = .55, 200, 2.3; X0, X1, Y0, Y1 = -1.95, 2.15, -1.5, 1.6; BOX = (1.0, .75, .55, .5); AT = (-.2, -.1); WALLS = box((X0 + X1) / 2, (Y0 + Y1) / 2, X1 - X0, Y1 - Y0) + box(*BOX); A = np.array([tau * i / N - pi / 2 for i in range(N)])
T1, T2, TURN, RAIN = .7, 9., 6., (.2, 15.6); FALL = HIGH * 18 / 17.28; WIDE = .032; rng = np.random.default_rng(7); M = 520; DX, DY, DZ = rng.uniform(X0, X1, M), rng.uniform(Y0, Y1, M), rng.uniform(0, HIGH, M)      # units per second (slow motion), every drop falls 18 times in one round of the film; a drop counts if it is this near to the beam
ways = np.array([hit(AT, (cos(a), sin(a)), WALLS)[0] - .03 for a in A]); RIGHT = np.stack([AT[0] + ways * np.cos(A), AT[1] + ways * np.sin(A), 0 * A + Z], 1)
def drops(t): return (DZ - FALL * t) % HIGH
def first(i, t):
    """The way to the first thing the beam meets: a drop or the wall."""
    a = A[i]; dx, dy = DX - AT[0], DY - AT[1]; along = dx * cos(a) + dy * sin(a); off = np.abs(-dx * sin(a) + dy * cos(a)); ok = (off < WIDE) & (np.abs(drops(t) - Z) < .07) & (along > .3) & (along < ways[i]); return along[ok].min() if ok.any() else None
F = [first(i, T1 + TURN * i / N) for i in range(N)]; BAD = np.array([q is not None for q in F]); short = np.array([w if q is None else q for q, w in zip(F, ways)]); WRONG = np.stack([AT[0] + short * np.cos(A), AT[1] + short * np.sin(A), 0 * A + Z], 1)
def build(f):
    f.seconds = 17.28; low = .14; f.done(f.box((X1 - X0 + .2, Y1 - Y0 + .2, .04), ((X0 + X1) / 2, (Y0 + Y1) / 2, 0)), f.LINE, .01)
    for sx, sy, x, y, h in ((X1 - X0 + .2, .1, (X0 + X1) / 2, Y1 + .05, .6), (.1, Y1 - Y0, X1 + .05, (Y0 + Y1) / 2, .6), (.1, Y1 - Y0, X0 - .05, (Y0 + Y1) / 2, low), (X1 - X0 + .2, .1, (X0 + X1) / 2, Y0 - .05, low)): f.done(f.box((sx, sy, h), (x, y, h / 2)), f.STILL, .012)
    f.done(f.box((BOX[2], BOX[3], .6), (BOX[0], BOX[1], .3)), f.PIN, .02); head = scanner(f, (*AT, Z), .16); beam = Ray(f, glow(f, RED, 5)[0], .012); good, bad = Dots(f, N, glow(f, BLUE, 3)[0], .026), Dots(f, N, glow(f, ORANGE, 5)[0], .042); rain = Dots(f, M, glow(f, (.55, .75, .95), 1.1, .6)[0], .017, 1); rain.V = rain.V * (.55, .55, 4.5)
    f.stage((.1, 0, .35), 1.32, high=48, side=-68); f.heading("LIDAR|in the rain", "drops send light back too", "the first echo may be a drop,|the last one is the wall"); case = lambda t: 0 if t < 8.4 else 1; u = lambda t: (t - (T1, T2)[case(t)]) / TURN; clear = lambda t: 1 - ease((t - (7.6, 15.9)[case(t)]) / .5); now = lambda t: min(N - 1, max(0, int(u(t) * N))); on = lambda t: 0 <= u(t) < 1
    seen = lambda t: u(t) > 0 and clear(t) > .5; wrong = lambda t: int(BAD[:now(t) + 1].sum()) if seen(t) and case(t) == 0 else 0
    line(f, "counts", lambda t: ("first echo", "last echo")[case(t)], lambda t: 1, 250); line(f, "points", lambda t: f"{now(t) + 1 if seen(t) else 0}", lambda t: int(seen(t)), 250); line(f, "drops", lambda t: f"{wrong(t)}", lambda t: 2 if wrong(t) else int(seen(t)), 250)
    def pose(t):
        i, k, v = case(t), now(t), u(t); a = A[0] + tau * min(1, max(0, v)); head.matrix_world = Matrix.Translation((*AT, Z)) @ Matrix.Rotation(a, 4, "Z"); q = (WRONG if i == 0 else RIGHT)[k]
        if on(t): beam.put((AT[0] + .16 * cos(a), AT[1] + .16 * sin(a), Z), q)
        else: beam.hide()
        s = (np.arange(N) <= k) * (v > 0) * clear(t); m = BAD if i == 0 else 0 * BAD; good.put(RIGHT, s * (1 - m)); bad.put(WRONG, s * m)
        wet = ease((t - RAIN[0]) / .5) * (1 - ease((t - RAIN[1] - .6) / .5)); z = drops(t); rain.put(np.stack([DX, DY, z], 1), wet * np.minimum(1, np.minimum(z / .1, (HIGH - z) / .3)))
    return pose
if __name__ == "__main__": print(BAD.sum(), "of", N)
