"""Ultrasonic sensor and a tilted wall: a smooth wall sends the echo away like a mirror. From about 30 degrees the echo is too weak, at 60 degrees it is gone.
The sensor of this example needs at least a tenth of the full echo (20 dB)."""
from math import cos, pi, radians
from mathutils import Matrix
from motion.look import shown
from motion.sound import echo
from motion.waves import BLUE, YELLOW, Sheet, Wall, echo_way, field, line, paint, sensor

METRE = 3.6; WAY = METRE / 2.6; S = (-1.8, 0.); X = .36; TILTS, LONG, SEND, NEEDS = (0, 15, 30, 60), 5.0, .7, .1
def reading(tilt):
    """Strength of the echo, seconds of film until it is back, distance in cm or None."""
    w = echo_way(S, Wall(X, 0, radians(tilt)), S); e = float(echo(radians(tilt))) if w else 0.; return e, (w or 2 * (X - S[0])) / WAY, w / 2 / METRE * 100 if e >= NEEDS else None
R = [reading(q) for q in TILTS]
def build(f):
    f.seconds = LONG * len(TILTS); Z = .62; ease = lambda u: (1 - cos(pi * min(1., max(0., u)))) / 2; case = lambda t: min(len(TILTS) - 1, int(t / LONG))
    def tilt(t): i = case(t); u = ease((t - i * LONG - 4.4) / .6); return TILTS[i] + (TILTS[(i + 1) % len(TILTS)] - TILTS[i]) * u
    sensor(f, (S[0] - .12, 0, Z)); w = f.group(f.done(f.box((.12, 2.4, 1.25), (.06, 0, .625)), f.STILL, .02), f.done(f.box((.5, 2.4, .06), (.12, 0, .03)), f.STILL, .015)); sheet = Sheet(f, -2.0, 2.4, -1.9, 1.7, Z)
    f.stage((.1, 0, .35), 1.32, high=42, side=-62); f.heading("Tilted|wall", "a smooth wall is a mirror for sound", "the more it is tilted,|the more echo is lost")
    def known(t): i = case(t); return t - i * LONG >= SEND + R[i][1] and t - i * LONG < 4.5
    state = lambda t: 0 if not known(t) else 1 if R[case(t)][2] else 2
    line(f, "tilt", lambda t: f"{tilt(t):.0f}°", lambda t: 1); line(f, "echo", lambda t: f"{100 * R[case(t)][0]:.0f} %" if known(t) else "...", state); line(f, "d", lambda t: "..." if not known(t) else f"{R[case(t)][2]:.0f} cm" if R[case(t)][2] else "no echo", state)
    def pose(t):
        a = radians(tilt(t)); w.matrix_world = Matrix.Translation((X, 0, 0)) @ Matrix.Rotation(a, 4, "Z"); u = t - case(t) * LONG - SEND
        o, e = field(sheet.X, sheet.Y, S, 0., u * WAY, Wall(X, 0, a)); k = 1 - ease((u - 3.4) / .3); paint(sheet, [(o * k, BLUE), (e * k, YELLOW)] if u > 0 else [])
    return pose
