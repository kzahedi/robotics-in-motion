"""LIDAR on a robot that drives during the scan: each point is measured from another place. Drawn as if the robot stood still, the room is bent; with the way of the robot included it is right again."""
from math import cos, pi, sin, tau
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, ORANGE, RED, Dots, Ray, ease, glow, hit, line
from sensors.lidar_scan import box

Z, N = .56, 200; X0, X1, Y0, Y1 = -1.95, 2.15, -1.5, 1.6; BOX = (.95, .85, .5, .5); FROM, WAY = (-.65, -.05), .9      # the robot drives 0.9 m in one turn
WALLS = box((X0 + X1) / 2, (Y0 + Y1) / 2, X1 - X0, Y1 - Y0) + box(*BOX); A = [tau * i / N - pi / 2 for i in range(N)]
def scan(way):
    """Where the points are, and where they seem to be if nobody thinks of the robot's way."""
    P, W = [], []
    for i, a in enumerate(A): at = (FROM[0] + way * i / N, FROM[1]); d = hit(at, (cos(a), sin(a)), WALLS)[0] - .03; v = (cos(a) * d, sin(a) * d); P.append((at[0] + v[0], at[1] + v[1], Z)); W.append((FROM[0] + v[0], FROM[1] + v[1], Z))
    return np.array(P), np.array(W)
STILL, _ = scan(0.); TRUE, WRONG = scan(WAY); T1, T2, TURN, FIX = .7, 7., 4., 12.4
def build(f):
    f.seconds = 17.; low = .14; f.done(f.box((X1 - X0 + .2, Y1 - Y0 + .2, .04), ((X0 + X1) / 2, (Y0 + Y1) / 2, 0)), f.LINE, .01)
    for sx, sy, x, y, h in ((X1 - X0 + .2, .1, (X0 + X1) / 2, Y1 + .05, .5), (.1, Y1 - Y0, X1 + .05, (Y0 + Y1) / 2, .5), (.1, Y1 - Y0, X0 - .05, (Y0 + Y1) / 2, low), (X1 - X0 + .2, .1, (X0 + X1) / 2, Y0 - .05, low)): f.done(f.box((sx, sy, h), (x, y, h / 2)), f.STILL, .012)
    f.done(f.box((BOX[2], BOX[3], .5), (BOX[0], BOX[1], .25)), f.PIN, .02)
    car = f.group(f.done(f.box((.62, .4, .14), (0, 0, .19)), f.STILL, .03), *[f.done(f.cylinder(.11, .07, (x, y, .13), "y"), f.LINE, .012) for x in (-.19, .19) for y in (-.24, .24)], f.done(f.cylinder(.14, .16, (0, 0, .34)), f.STILL, .012)); head = f.group(f.done(f.cylinder(.13, .2, (0, 0, 0)), f.MOVES, .02), f.done(f.box((.04, .14, .1), (.12, 0, 0)), f.LINE, .006))
    beam = Ray(f, glow(f, RED, 5)[0], .012); spot = Dots(f, 1, glow(f, RED, 6)[0], .055, 3); good, bad = Dots(f, N, glow(f, BLUE, 3)[0], .027), Dots(f, N, glow(f, ORANGE, 3)[0], .027)
    f.stage((.1, 0, .3), 1.37, high=54, side=-68); f.heading("Bent|room", "driving while scanning", "each point is measured|from another place")
    case = lambda t: 0 if t < 6.2 else 1; T = lambda t: (T1, T2)[case(t)]; part = lambda t: min(1., max(0., (t - T(t)) / TURN)); fix = lambda t: ease((t - FIX) / 1.2); clear = lambda t: 1 - ease((t - 5.4) / .5) if t < 6.2 else 1 - ease((t - 15.9) / .5)
    way = lambda t: 0. if case(t) == 0 else WAY * part(t) * (1 - ease((t - 16.) / .9)); drives = lambda t: case(t) == 1 and 0 < part(t) < 1
    def off(t): return WAY * part(t) * (1 - fix(t)) if case(t) else 0.
    line(f, "speed", lambda t: f"{WAY / TURN if drives(t) else 0:.2f} m/s", lambda t: 1, 250); line(f, "error", lambda t: f"{off(t):.2f} m" if part(t) > 0 and clear(t) > .5 else "...", lambda t: 0 if part(t) == 0 or clear(t) <= .5 else 2 if off(t) > .1 else 1, 250); line(f, "map", lambda t: "..." if part(t) < .3 or clear(t) <= .5 else "bent" if off(t) > .1 else "with driving" if case(t) else "right", lambda t: 0 if part(t) < .3 or clear(t) <= .5 else 2 if off(t) > .1 else 1, 250)
    def pose(t):
        i, u = case(t), part(t); x, y = FROM[0] + way(t), FROM[1]; a = tau * u - pi / 2; car.matrix_world = Matrix.Translation((x, y, 0)); head.matrix_world = Matrix.Translation((x, y, Z)) @ Matrix.Rotation(a, 4, "Z"); k = min(N, int(u * N) + 1) if u > 0 else 0; on = 0 < u < 1
        if on: q = (TRUE if i else STILL)[k - 1]; beam.put((x + cos(a) * .13, y + sin(a) * .13, Z), q); spot.put([q])
        else: beam.hide(); spot.put([(0, 0, 0)], 0)
        s = np.where(np.arange(N) < k, clear(t), 0.); m = fix(t) if i else 1.; P = STILL if i == 0 else WRONG + (TRUE - WRONG) * m; good.put(P, s * (m if i else 1.)); bad.put(P, s * (1 - m) if i else 0 * s)
    return pose
