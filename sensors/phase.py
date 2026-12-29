"""Phase measurement: the light does not flash, it gets brighter and darker all the time, like a wave. The echo comes back shifted, and the shift gives the distance. But after one whole wave everything looks the same again.
Example: 10 million waves per second; one wave there and back is 15 metres."""
from math import cos, pi, sin, tau
import numpy as np
from mathutils import Matrix, Vector
from motion.light import BLUE, ORANGE, YELLOW, Wire, ease, glow
from motion.panel import Signal, number, row

FREQ = 10e6; LIGHT = 299792458.; WAVE = LIGHT / FREQ; HALF = WAVE / 2; M = 3.55 / 22.; X0, Z = -1.75, .85; SLOW = .55      # wave length 30 m; metres in the film; how many waves per second are shown
def far(t): return 4. + 3.5 * ease((t - 1.4) / 2.4) + 11.5 * ease((t - 6.8) / 1.6) - 15 * ease((t - 13.2) / 1.4)
def phase(t): return 2 * far(t) / WAVE % 1.      # parts of a wave
def measured(t): return phase(t) * HALF
def build(f):
    f.seconds = 15.; f.done(f.box((.46, .5, .42), (X0 - .25, 0, Z)), f.MOVES, .03); [f.done(f.cylinder(.085, .06, (X0, y, Z), "x"), f.LINE, .008) for y in (.12, -.12)]; f.done(f.box((.12, .12, Z - .2), (X0 - .25, 0, (Z - .2) / 2)), f.STILL, .012); f.done(f.box((.55, .7, .06), (X0 - .25, 0, .03)), f.STILL, .015)
    wall = f.group(f.done(f.box((.1, 1.4, 1.5), (.05, 0, .75)), f.STILL, .015), f.done(f.box((.4, 1.4, .06), (.1, 0, .03)), f.STILL, .012)); n = 240; go, come = Wire(f, n, glow(f, BLUE, 3)[0], .016), Wire(f, n, glow(f, YELLOW, 3)[0], .016); [f.done(f.box((.012, .5 if k % 2 == 0 else .3, .01), (X0 + M * 5 * k, -1., .01)), f.PIN, 0) for k in range(5)]
    f.stage((-.05, 0, .62), 1.22, high=20, side=-78); f.heading("Phase", "the shift of the wave = distance", "after one whole wave,|everything looks the same"); wrong = lambda t: abs(measured(t) - far(t)) > .5
    row(f, ("true",), (lambda t: number(far(t), " m", 1),), lambda t: 1, column=320); row(f, ("shift",), (lambda t: number(360 * phase(t), "°"),), lambda t: 1, column=320); row(f, ("measured",), (lambda t: number(measured(t), " m", 1),), lambda t: 2 if wrong(t) else 1, column=320); A, B = Signal(f, 200, BLUE, 4), Signal(f, 200, YELLOW, 4)
    def pose(t):
        d = far(t); wall.matrix_world = Matrix.Translation((X0 + d * M, 0, 0)); s = np.linspace(0, d, n); w = lambda way: np.sin(tau * (SLOW * t - way / WAVE)); go.put(np.stack([X0 + s * M, 0 * s + .12, Z + .2 * w(s)], 1)); come.put(np.stack([X0 + s * M, 0 * s - .12, Z + .2 * w(2 * d - s)], 1))
        u = np.linspace(0, 2., 200); X = np.linspace(96, 560, 200); A.put(X, 965 - 42 * np.sin(tau * (SLOW * t - 2 + u))); B.put(X, 965 - 42 * np.sin(tau * (SLOW * t - 2 + u - 2 * d / WAVE)))
    return pose
