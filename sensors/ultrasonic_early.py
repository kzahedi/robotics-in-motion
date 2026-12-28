"""Ultrasonic sensor that sends too fast: the echo of the first pulse comes back after the second pulse has left, and is taken for its echo."""
from math import cos, pi
from motion.waves import BLUE, PINK, YELLOW, Sheet, Wall, echo_way, field, line, paint, sensor

METRE = 3.6; WAY = METRE / 2.6; S, X = (-1.8, 0.), 1.8; T1, T2, GAP = .6, 8.0, 3.4      # first case: one pulse. Second case: two pulses, GAP seconds of film apart
BACK = echo_way(S, Wall(X), S) / WAY; cm = lambda seconds: seconds * WAY / 2 / METRE * 100
def build(f):
    f.seconds = 16; Z = .62; ease = lambda u: (1 - cos(pi * min(1., max(0., u)))) / 2; wall = Wall(X)
    sensor(f, (S[0] - .12, 0, Z)); f.done(f.box((.12, 2.4, 1.25), (X + .06, 0, .625)), f.STILL, .02); f.done(f.box((.5, 2.4, .06), (X + .12, 0, .03)), f.STILL, .015); sheet = Sheet(f, -2.0, 2.4, -1.7, 1.7, Z)
    f.stage((.1, 0, .35), 1.32, high=42, side=-62); f.heading("Echo of an|earlier pulse", "wait before you send again", "pulse 2 leaves too soon:|echo 1 counts as echo 2")
    case = lambda t: 1 if t >= 7.6 else 0; known = lambda t: T1 + BACK <= t < 7.3 if case(t) == 0 else T2 + BACK <= t < 15.6
    line(f, "true", lambda t: f"{cm(BACK):.0f} cm", lambda t: 1); line(f, "d", lambda t: "..." if not known(t) else f"{cm(BACK - GAP * case(t)):.0f} cm", lambda t: 0 if not known(t) else 1 + case(t))
    def pose(t):
        i = case(t); k = 1 - ease((t - (6.6, 14.9)[i]) / .5); L = []
        for t0, colour, back in (((T1, BLUE, YELLOW),), ((T2, BLUE, YELLOW), (T2 + GAP, PINK, PINK)))[i]:
            if t > t0: o, e = field(sheet.X, sheet.Y, S, 0., (t - t0) * WAY, wall); L += [(o * k, colour), (e * k, back)]
        paint(sheet, L)
    return pose
