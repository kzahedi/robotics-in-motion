"""Two LIDARs in one room: when scanner 1 looks at a place that scanner 2 lights up at that moment, it takes the foreign light for its own echo and measures a wrong distance. If every scanner sends its own pattern of flashes, it knows its own light again.
Scanner 2 turns 13.3 times faster here, and the beams are wider than in reality, so that it happens often enough to be seen."""
from math import atan2, cos, hypot, pi, sin, tau
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, ORANGE, PINK, RED, Dots, Ray, ease, glow, hit, line, scanner
from sensors.lidar_scan import box

Z, N = .55, 220; X0, X1, Y0, Y1 = -1.95, 2.15, -1.5, 1.6; BOX = (.5, .85, .5, .45); ONE, TWO = (-.95, -.25), (1.35, -.35); FAST, SEES = 13.3, .22      # places of the scanners; how much faster the second one turns; radians within which foreign light gets in
WALLS = box((X0 + X1) / 2, (Y0 + Y1) / 2, X1 - X0, Y1 - Y0) + box(*BOX); A = np.array([tau * i / N - pi / 2 for i in range(N)]); T1, T2, TURN = .7, 8.4, 5.6
ways = np.array([hit(ONE, (cos(a), sin(a)), WALLS)[0] - .03 for a in A]); RIGHT = np.stack([ONE[0] + ways * np.cos(A), ONE[1] + ways * np.sin(A), 0 * A + Z], 1)
def other(i): b = .9 + FAST * tau * i / N; w = hit(TWO, (cos(b), sin(b)), WALLS)[0]; return b, (TWO[0] + w * cos(b), TWO[1] + w * sin(b))
def foreign(i):
    """Does light of scanner 2 get into scanner 1? Either its spot lies where scanner 1 looks, or the two look at each other."""
    b, p = other(i); off = lambda q: abs((atan2(q[1] - ONE[1], q[0] - ONE[0]) - A[i] + pi) % tau - pi); d = hypot(p[0] - ONE[0], p[1] - ONE[1]); free = hit(ONE, ((p[0] - ONE[0]) / d, (p[1] - ONE[1]) / d), WALLS)[0] > d - .02; face = abs((atan2(ONE[1] - TWO[1], ONE[0] - TWO[0]) - b + pi) % tau - pi) < SEES * 1.5 and off(TWO) < SEES * 1.5; return (off(p) < SEES and free) or face
BAD = np.array([foreign(i) for i in range(N)]); rng = np.random.default_rng(3); short = np.where(BAD, ways * rng.uniform(.25, .85, N), ways); WRONG = np.stack([ONE[0] + short * np.cos(A), ONE[1] + short * np.sin(A), 0 * A + Z], 1)
def build(f):
    f.seconds = 16.; low = .14; f.done(f.box((X1 - X0 + .2, Y1 - Y0 + .2, .04), ((X0 + X1) / 2, (Y0 + Y1) / 2, 0)), f.LINE, .01)
    for sx, sy, x, y, h in ((X1 - X0 + .2, .1, (X0 + X1) / 2, Y1 + .05, .6), (.1, Y1 - Y0, X1 + .05, (Y0 + Y1) / 2, .6), (.1, Y1 - Y0, X0 - .05, (Y0 + Y1) / 2, low), (X1 - X0 + .2, .1, (X0 + X1) / 2, Y0 - .05, low)): f.done(f.box((sx, sy, h), (x, y, h / 2)), f.STILL, .012)
    f.done(f.box((BOX[2], BOX[3], .6), (BOX[0], BOX[1], .3)), f.PIN, .02); heads = [scanner(f, (*q, Z), .16) for q in (ONE, TWO)]
    for q, c in ((ONE, RED), (TWO, PINK)): f.done(f.cylinder(.1, .02, (*q, Z + .13)), glow(f, c, 3)[0], 0)
    b1, b2 = Ray(f, glow(f, RED, 5)[0], .012), Ray(f, glow(f, PINK, 5)[0], .012); good, bad = Dots(f, N, glow(f, BLUE, 3)[0], .025), Dots(f, N, glow(f, ORANGE, 5)[0], .038)
    f.stage((.1, 0, .3), 1.32, high=54, side=-68); f.heading("Two|LIDARs", "one sees the light of the other", "foreign light looks like an echo|from a wrong distance"); case = lambda t: 0 if t < 7.9 else 1; u = lambda t: (t - (T1, T2)[case(t)]) / TURN; clear = lambda t: 1 - ease((t - (7.2, 15.2)[case(t)]) / .5); now = lambda t: min(N - 1, max(0, int(u(t) * N))); on = lambda t: 0 <= u(t) < 1
    wrong = lambda t: int(BAD[:now(t) + 1].sum()) if u(t) > 0 and case(t) == 0 and clear(t) > .5 else 0
    line(f, "flashes", lambda t: ("all the same", "own pattern")[case(t)], lambda t: 1, 270); line(f, "points", lambda t: f"{now(t) + 1 if u(t) > 0 and clear(t) > .5 else 0}", lambda t: int(u(t) > 0 and clear(t) > .5), 270); line(f, "wrong", lambda t: f"{wrong(t)}", lambda t: 2 if wrong(t) else int(u(t) > 0 and clear(t) > .5), 270)
    def pose(t):
        i, k = case(t), now(t); v = u(t); a = A[0] + tau * min(1, max(0, v)); b = .9 + FAST * tau * min(1., max(0., v)); b = b if v < 1 else b + (.9 + tau * 14 - (.9 + FAST * tau)) * ease((v - 1) * TURN / 1.2)
        for h, q, w in zip(heads, (ONE, TWO), (a, b)): h.matrix_world = Matrix.Translation((*q, Z)) @ Matrix.Rotation(w, 4, "Z")
        if on(t): b1.put((ONE[0] + .16 * cos(a), ONE[1] + .16 * sin(a), Z), RIGHT[k]); w = hit(TWO, (cos(b), sin(b)), WALLS)[0]; b2.put((TWO[0] + .16 * cos(b), TWO[1] + .16 * sin(b), Z), (TWO[0] + w * cos(b), TWO[1] + w * sin(b), Z))
        else: b1.hide(); b2.hide()
        s = (np.arange(N) <= k) * (v > 0) * clear(t); m = BAD if i == 0 else 0 * BAD; good.put(RIGHT, s * (1 - m)); bad.put(WRONG, s * m)
    return pose
