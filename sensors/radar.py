"""Radar: radio waves come back from a car. If it comes closer, the waves are pushed together, if it drives away, they are pulled apart (Doppler effect), and that gives the speed. If it drives sideways, nothing changes, and the radar sees no speed.
Numbers for 77 GHz. In the film the waves are much longer and slower, so that the effect can be seen."""
from math import atan2, cos, hypot, pi, sin, tau
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, YELLOW, ease, glow
from motion.waves import Sheet, line, paint
from motion.panel import number

S, Z = (-1.75, 0.), .42; C, LONG = .8, .2; REAL = 20. / .2; HERTZ, LIGHT = 77e9, 299792458.; L = 20.      # speed and length of the waves in the film; 0.2 units per second are 20 m/s
def ramp(t, a, b, s=.5):
    """0 to 1 between a and b with constant speed and soft ends."""
    u = np.clip(t, a, b) - a; T = b - a; v = 1 / (T - s); return np.where(u < s, v * u * u / 2 / s, np.where(u > T - s, 1 - v * (T - u) ** 2 / 2 / s, v * (u - s / 2)))
def polar(t):
    t = np.asarray(t, float) % L; r = 3.05 - 1.15 * ramp(t, .4, 6.4) + .65 * ramp(t, 7., 10.6) + .5 * ramp(t, 17.1, 19.8); a = .15 * (ramp(t, 11., 14.) * 2 - ramp(t, 14., 17.) * 2); return r, a
def car(t): r, a = polar(t); return S[0] + r * np.cos(a), S[1] + r * np.sin(a)
def speeds(t, h=.02):
    (x0, y0), (x1, y1) = car(t - h), car(t + h); r0, r1 = polar(t - h)[0], polar(t + h)[0]; return hypot(x1 - x0, y1 - y0) / 2 / h * REAL, float(r0 - r1) / 2 / h * REAL      # true speed; speed towards the radar
def build(f):
    f.seconds = L; sheet = Sheet(f, -1.95, 2.2, -1.75, 1.75, Z, 150); f.done(f.box((.12, .5, .4), (S[0] - .1, 0, Z)), f.MOVES, .03); f.done(f.box((.03, .42, .32), (S[0] - .03, 0, Z)), f.LINE, .01); f.done(f.box((.09, .09, Z - .1), (S[0] - .1, 0, (Z - .1) / 2)), f.STILL, .01); f.done(f.box((.45, .5, .06), (S[0] - .1, 0, .03)), f.STILL, .015)
    c = f.group(f.done(f.box((.62, .32, .16), (0, 0, .19)), f.DRIVEN, .05), f.done(f.box((.32, .27, .14), (-.03, 0, .33)), f.LINE, .04), *[f.done(f.cylinder(.085, .06, (x, y, .085), "y"), f.LINE, .012) for x in (-.19, .19) for y in (-.16, .16)])
    f.stage((.1, 0, .2), 1.28, high=46, side=-72); f.heading("Radar", "the echo changes its wave length", "closer: pushed together,|away: pulled apart, sideways: same"); part = lambda t: speeds(t)
    sideways = lambda t: 11. < t < 17. and part(t)[0] > 4; line(f, "true", lambda t: number(part(t)[0], " m/s"), lambda t: 1, 270); line(f, "shift", lambda t: ("+" if part(t)[1] > .5 else "") + number(2 * part(t)[1] / LIGHT * HERTZ / 1000, " kHz", 1), lambda t: 2 if sideways(t) else 1, 270); line(f, "speed", lambda t: number(abs(part(t)[1]), " m/s"), lambda t: 2 if sideways(t) else 1, 270)
    X, Y = sheet.X, sheet.Y; R = np.hypot(X - S[0], Y - S[1]); A = np.arctan2(Y - S[1], X - S[0]); cone = np.clip((.62 - np.abs(A)) / .2, 0, 1); fr = C / LONG
    def pose(t):
        x, y = car(t); h = .06; (x0, y0), (x1, y1) = car(t - h), car(t + h); r, a = polar(t); c.matrix_world = Matrix.Translation((float(x), float(y), 0)) @ Matrix.Rotation(turn(t), 4, "Z")
        out = cone * (.5 + .5 * np.cos(tau * fr * (t - R / C))) ** 2 * .42 / np.sqrt(np.maximum(R, .4) / .4); q = np.full(X.shape, t - 1.)
        for _ in range(14): u, v = car(q); q = t - np.hypot(X - u, Y - v) / C
        u, v = car(q); D = np.hypot(X - u, Y - v); back = np.arctan2(Y - v, X - u) - np.arctan2(S[1] - v, S[0] - u); back = np.abs((back + pi) % tau - pi); W = q - np.hypot(u - S[0], v - S[1]) / C
        echo = np.clip((1.05 - back) / .4, 0, 1) * (.5 + .5 * np.cos(tau * fr * W)) ** 2 * .75 / np.sqrt(np.maximum(D, .35) / .35); paint(sheet, [(out, BLUE), (echo, YELLOW)])
    def turn(t):
        """Along the beam first, then across it: the car turns on the spot in between."""
        return pi + 0 * t if t < 10.6 else pi + (pi / 2 - pi) * ease((t - 10.6) / .4) + polar(t)[1] if t < 17. else pi / 2 + (pi / 2) * ease((t - 17.) / .3)
    return pose
