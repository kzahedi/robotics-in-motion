"""Two ultrasonic sensors: the first one hears the pulse of the second one and measures a distance that is too short."""
from math import cos, pi
from motion.waves import BLUE, ORANGE, PINK, YELLOW, Sheet, Wall, echo_way, field, line, paint, sensor

METRE = 3.6; WAY = METRE / 2.6; A, B, X = (-1.8, .6), (-1.8, -.6), .9; SENDS, EARLIER = (.8, 8.9), 1.5      # when sensor 1 sends, and how much earlier sensor 2 does
OWN, OTHER = echo_way(A, Wall(X), A) / WAY, echo_way(B, Wall(X), A) / WAY - EARLIER; cm = lambda seconds: seconds * WAY / 2 / METRE * 100
def build(f):
    f.seconds = 15; Z = .62; ease = lambda u: (1 - cos(pi * min(1., max(0., u)))) / 2; wall = Wall(X, half=1.5)
    for q, colour in ((A, BLUE), (B, PINK)): sensor(f, (q[0] - .12, q[1], Z)); f.done(f.box((.09, 1.02, .05), (q[0] - .24, q[1], Z + .275)), f.flat(colour, 1.2), 0)      # a stripe in the colour of its sound
    f.done(f.box((.12, 3., 1.25), (X + .06, 0, .625)), f.STILL, .02); f.done(f.box((.5, 3., .06), (X + .12, 0, .03)), f.STILL, .015); sheet = Sheet(f, -2.0, 2.0, -1.9, 1.9, Z)
    f.stage((-.1, 0, .35), 1.32, high=42, side=-62); f.heading("Two|sensors", "sensor 1 hears sensor 2", "every sound counts as echo,|also that of the neighbour")
    case = lambda t: 1 if t >= 7.2 else 0; first = (OWN, OTHER); known = lambda t: SENDS[case(t)] + first[case(t)] <= t < (6.9, 14.6)[case(t)]; state = lambda t: 0 if not known(t) else 1 + case(t)
    line(f, "true", lambda t: f"{cm(OWN):.0f} cm", lambda t: 1); line(f, "d 1", lambda t: f"{cm(first[case(t)]):.0f} cm" if known(t) else "...", state)
    def pose(t):
        i = case(t); k = 1 - ease((t - (6.2, 13.9)[i]) / .5); L = []; u = t - SENDS[i]
        if u > 0: o, e = field(sheet.X, sheet.Y, A, 0., u * WAY, wall); L += [(o * k, BLUE), (e * k, YELLOW)]
        if i and u > -EARLIER: o, e = field(sheet.X, sheet.Y, B, 0., (u + EARLIER) * WAY, wall); L += [(o * k, PINK), (e * k, PINK)]
        paint(sheet, L)
    return pose
