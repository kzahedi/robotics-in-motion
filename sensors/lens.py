"""Lens distortion: a wide lens bends straight lines. With the picture of a known pattern (calibration) the bending can be measured and taken out: r' = r (1 + k r²)."""
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, ORANGE, Ray, ease, glow
from motion.panel import Signal, number, row

KL = -.32; F = 300; NY, NZ, STEP = 9, 7, .30; X, K = 1.15, np.array([-1.25, 0., 1.1]); FIT, BACK = (6.2, 9.4), 12.6      # how much the lens bends; focal length in pixels; lines of the board; places of board and lens
def bend(u, v, k): r2 = u * u + v * v; return u * (1 + k * r2), v * (1 + k * r2)
def left(t): return 1 - ease((t - FIT[0]) / (FIT[1] - FIT[0])) * (1 - ease((t - BACK) / 1.))      # how much of the bending is still there
def undo(u, v, k):
    """The point without the bending, step by step."""
    a, b = u, v
    for _ in range(12): r2 = a * a + b * b; a, b = u / (1 + k * r2), v / (1 + k * r2)
    return a, b
Y = (np.arange(NY) - (NY - 1) / 2) * STEP; ZZ = (np.arange(NZ) - (NZ - 1) / 2) * STEP; DEPTH = X - K[0]
def picture(y, z, t): u, v = bend(-y / DEPTH, z / DEPTH, KL); return undo(u, v, KL * (1 - left(t)))
def error(t): y, z = Y[-1], ZZ[-1]; u, v = picture(y, z, t); return np.hypot(u + y / DEPTH, v - z / DEPTH) * F
def build(f):
    f.seconds = 14.; w, h = (NY - 1) * STEP, (NZ - 1) * STEP; f.done(f.box((.06, w + .3, h + .3), (X + .04, 0, K[2])), f.material("paper", (.8, .8, .78), 0, .8), .01); m = f.LINE; f.done(f.box((.5, 1.6, .06), (X + .1, 0, .03)), f.STILL, .015)
    for y in Y: f.done(f.box((.012, .022, h), (X, y, K[2])), m, 0)
    for z in ZZ: f.done(f.box((.012, w, .022), (X, 0, K[2] + z)), m, 0)
    f.done(f.box((.36, .4, .36), K - (.36, 0, 0)), f.MOVES, .03); f.done(f.cylinder(.17, .16, K - (.12, 0, 0), "x"), f.LINE, .015); o = f.ball(.16, (0, 0, 0)); o.scale = (.6, 1, 1); o.location = K - (.05, 0, 0); f.done(o, f.material("glass", (.3, .55, .75), .2, .05), 0); f.done(f.box((.1, .1, .95), (K[0] - .36, 0, .47)), f.STILL, .01); f.done(f.box((.55, .7, .06), (K[0] - .36, 0, .03)), f.STILL, .015)
    e = glow(f, BLUE, 1.2, .4)[0]; [Ray(f, e, .006).put(K + (.05, 0, 0), (X, a * w / 2, K[2] + b * h / 2)) for a in (-1, 1) for b in (-1, 1)]
    f.stage((-.05, 0, .92), 1.26, high=24, side=-110); f.heading("Lens|distortion", "a wide lens bends straight lines", "a known pattern shows how much,|then it can be taken out"); on = lambda t: 1 if error(t) < 2 else 2
    row(f, ("error",), (lambda t: number(error(t), " px"),), on, column=250); n = 40; L = [Signal(f, n, BLUE, 3, 1.4) for _ in range(NY + NZ)]; true = [Signal(f, 2, (.5, .55, .6), 2, .5) for _ in range(NY + NZ)]; at = lambda u, v: (280 + u * 330, 962 - v * 230)
    for s in true: s.o.location.z = -.002
    SZ, SY = np.linspace(ZZ[0], ZZ[-1], n), np.linspace(Y[0], Y[-1], n)
    def pose(t):
        for i, s in enumerate(L): y, z = (np.full(n, Y[i]), SZ) if i < NY else (SY, np.full(n, ZZ[i - NY])); u, v = picture(y, z, t); s.put(*at(u, v)); true[i].put(*at(-np.array([y[0], y[-1]]) / DEPTH, np.array([z[0], z[-1]]) / DEPTH))
    return pose
