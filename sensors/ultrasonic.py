"""Ultrasonic sensor: a pulse goes out, the echo comes back, and the time gives the distance. About 900 times slower than in reality."""
from math import cos, pi
from mathutils import Matrix
from motion.look import shown
from motion.sound import SPEED
from motion.waves import Sheet, Shells, Wall, field, live, sensor

METRE = 3.6; WAY = 3.6 / 2.6      # one metre in the film, and how far the sound gets in a second of film
def build(f):
    f.seconds = 14; Z = .62; S = (-1.8, 0.); starts, far, near = (.6, 7.9), 1.8, .36; back = [t0 + 2 * (x - S[0]) / WAY for t0, x in zip(starts, (far, near))]
    ease = lambda u: (1 - cos(pi * min(1., max(0., u)))) / 2; x = lambda t: far + (near - far) * (ease((t - 6.5) / 1.1) - ease((t - 12.2) / 1.4))
    sensor(f, (S[0] - .12, 0, Z)); w = f.group(f.done(f.box((.12, 2.4, 1.25), (.06, 0, .625)), f.STILL, .02), f.done(f.box((.5, 2.4, .06), (.12, 0, .03)), f.STILL, .015)); sheet = Sheet(f, -2.0, 2.4, -1.7, 1.7, Z); out, echo = Shells(f, (.04, .62, .95), Z, .625), Shells(f, (1., .62, .05), Z, .625)
    f.stage((.1, 0, .35), 1.32, high=36, side=-62); f.heading("Ultrasonic|sensor", "distance = speed x time / 2", "sound goes out,|the echo comes back")
    def run(t): i = 1 if t >= starts[1] else 0; return i, max(0., t - starts[i]), back[i] - starts[i]
    def ms(t): i, u, e = run(t); return min(u, e) * WAY / METRE / SPEED * 1000
    on = lambda t: max(shown(t, starts[0], 6.6), shown(t, starts[1], 12.4)); heard = lambda t: max(shown(t, back[0], 6.6), shown(t, back[1], 12.4))
    live(f, "t", lambda t: f"{ms(t):.1f} ms", on); live(f, "d", lambda t: f"{ms(t) / 1000 * SPEED / 2 * 100:.0f} cm" if heard(t) > .02 else "...", heard)
    def pose(t):
        # First measurement in space; while the echo comes back, the flat cut appears in the shells. Second measurement: only the cut
        w.matrix_world = Matrix.Translation((x(t), 0, 0)); wall = Wall(x(t)); cut = ease((t - 3.6) / 1.0); sheet.show([field(sheet.X, sheet.Y, S, 0., (t - t0) * WAY, wall) for t0, end in zip(starts, (7.2, 13.)) if t0 < t < end], cut)
        way = (t - starts[0]) * WAY if t < 7.2 else 0; full = 1 - .65 * cut; out.show(S, 0., way, wall, False, full * (1 - ease((t - 4.6) / 1.2))); echo.show(S, 0., way, wall, True, full * (1 - ease((t - 6.2) / .8)))
    return pose
