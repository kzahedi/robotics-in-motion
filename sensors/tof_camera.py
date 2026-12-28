"""Time-of-flight camera: one flash for the whole picture, and every pixel measures how long its light was on the way."""
import numpy as np
from motion import seen
from motion.light import ease, line
from motion.panel import Picture, rainbow

K = np.array([-1.7, 0., .95]); NY, NZ = 32, 22; LIGHT = 299792458.; WAY = 1.25; T0 = .8; X = .35
G = np.array([(y, z) for z in np.linspace(.26, -.26, NZ) for y in np.linspace(.38, -.38, NY)]); D = np.concatenate([np.ones((len(G), 1)), G], 1); D /= np.linalg.norm(D, axis=1)[:, None]; L = seen.meet(K, D, X); DEPTH = L * D[:, 0]
def build(f):
    f.seconds = 12.; seen.build(f)(X); f.done(f.box((.32, .5, .34), K - (.18, 0, 0)), f.MOVES, .03)
    for y, m in ((.12, f.PIN), (-.12, f.LINE)): f.done(f.cylinder(.08, .06, K + (-.01, y, 0), "x"), m, .008)
    f.done(f.box((.1, .1, .72), (-1.88, 0, .42)), f.STILL, .01); f.done(f.box((.6, .7, .06), (-1.88, 0, .03)), f.STILL, .015); light = Picture(f, len(D), 2.4, space=True)
    f.stage((0, 0, .75), 1.3, high=24, side=-122); f.heading("ToF camera", "depth = speed x time / 2", "one flash, and every pixel|measures its own time"); out = lambda t: 1 - ease((t - 11.) / .7)
    panel = Picture(f, len(D), 1.3); way = lambda t: max(0., t - T0) * WAY; done = lambda t: (2 * L <= way(t)); last = 2 * L.max()
    line(f, "t", lambda t: f"{min(way(t), last) / LIGHT * 1e9:.1f} ns", lambda t: int(t > T0 and out(t) > .5), 230); line(f, "pixels", lambda t: f"{int(done(t).sum()) if out(t) > .5 else 0} / {len(D)}", lambda t: int(done(t).any() and out(t) > .5), 230)
    def pose(t):
        s = way(t); ok = done(t); C = rainbow((DEPTH - 1.4) / 2.1); back = s > L; p = np.where(back, 2 * L - s, s); size = np.where((s > 0) & ~ok, .026, 0.); c = np.where(back[:, None], (1., .62, .05), (.04, .62, .95)); P = K + D * np.clip(p, 0, L)[:, None]
        k = ease((t - T0 - last / WAY - .3) / .6)      # at the end the points stand in space, coloured by their depth
        if k > 0: P, size, c = K + D * (L - .012)[:, None], np.full(len(D), .034 * k * out(t)), C
        light.put(P, size, c); panel.put(np.stack([96 + 6 + (G[:, 0].max() - G[:, 0]) / .76 * 372, 846 + 6 + (.26 - G[:, 1]) / .52 * 205], 1), np.where(ok, 11.3 * out(t), 2.5), np.where(ok[:, None], C, .12))
    return pose
