"""Structured light: a projector throws a grid of infrared dots, a camera beside it sees them shifted; the nearer, the larger the shift. Z = f b / shift."""
import numpy as np
from motion import seen
from motion.light import RED, YELLOW, Ray, ease, glow, line
from motion.panel import Picture, rainbow

P0, K = np.array([-1.7, .42, .95]), np.array([-1.7, -.42, .95]); B = .84; F = 600; NY, NZ = 27, 17      # places of projector and camera, their distance in metres, focal length in pixels
D = np.array([(1., y, z) for z in np.linspace(.27, -.25, NZ) for y in np.linspace(.22, -.46, NY)]); D /= np.linalg.norm(D, axis=1)[:, None]
def build(f):
    f.seconds = 14.; head = seen.build(f); x = lambda t: .95 - .85 * ease((t - 2.6) / 2.2) + .85 * ease((t - 9.6) / 2.2)
    for p, m in ((P0, f.MOVES), (K, f.PIN)): f.done(f.box((.3, .3, .26), p - (.17, 0, 0)), m, .03); f.done(f.cylinder(.08, .06, p - (.01, 0, 0), "x"), f.LINE, .008)
    f.done(f.box((.12, 1.2, .06), (-1.87, 0, .77)), f.STILL, .01); f.done(f.box((.1, .1, .74), (-1.87, 0, .37)), f.STILL, .01); f.done(f.box((.6, .9, .06), (-1.87, 0, .03)), f.STILL, .015)
    dots = Picture(f, len(D), 2.4, space=True); go, come = Ray(f, glow(f, RED, 5)[0], .012), Ray(f, glow(f, YELLOW, 4)[0], .012)
    f.stage((0, 0, .75), 1.3, high=24, side=-122); f.heading("Dot grid", "depth = f · b / shift", "infrared dots, seen from the side:|the nearer, the larger the shift")
    panel = Picture(f, len(D), 1.7)
    def look(t):
        s = seen.meet(P0, D, x(t)); P = P0 + D * s[:, None]; q = P - K; return P, q[:, 0], F * q[:, 1] / q[:, 0], F * q[:, 2] / q[:, 0], seen.sees(K, P, x(t))
    mid = int(np.argmin(np.abs(D[:, 1] / D[:, 0] + .42 / 2.1) + np.abs(D[:, 2] / D[:, 0] + .005)))      # a dot that stays on the head
    line(f, "shift", lambda t: f"{F * B / look(t)[1][mid]:.0f} px", lambda t: 1, 230); line(f, "depth", lambda t: f"{look(t)[1][mid]:.2f} m", lambda t: 1, 230)
    def pose(t):
        head(x(t)); P, z, u, v, ok = look(t); k = ease((t - 5.6) / 1.) * (1 - ease((t - 12.6) / 1.)); C = (1 - k) * np.array([1., .06, .04]) + k * rainbow((z - 1.) / 2.5); size = np.full(len(D), .034); size[mid] = .06
        dots.put(P - D * .012, size, C); c = C.copy(); w = np.where(ok, 7., 0.); w[mid] = 13.; panel.put(np.stack([300 - u * .62, 925 - v * .62], 1), w, c); go.put(P0, P[mid]); come.put(P[mid], K)
    return pose
