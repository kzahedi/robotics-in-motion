"""When a depth camera with infrared dots sees nothing: black swallows the dots, a mirror sends them away, and the sun is much brighter than the dots."""
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, ORANGE, RED, YELLOW, WHITE, Ray, ease, glow
from motion.panel import Picture, number, rainbow, row

P0, K = np.array([-1.75, .16, .85]), np.array([-1.75, -.16, .85]); WALL, R = 1.7, .36; BALLS = ((.55, .74, .62), (.55, 0., .62), (.55, -.74, .62)); NAMES = ("white", "black", "mirror")      # x, y, z of the balls
NY, NZ = 39, 21; D = np.array([(1., y, z) for z in np.linspace(.20, -.24, NZ) for y in np.linspace(.50, -.50, NY)]); D /= np.linalg.norm(D, axis=1)[:, None]
def meet(p):
    s = (WALL - p[0]) / D[:, 0]; kind = np.zeros(len(D), int)
    for i, c in enumerate(BALLS): q = p - np.array(c); b = D @ q; k = b * b - (q @ q - R * R); w = -b - np.sqrt(np.maximum(k, 0)); ok = (k > 0) & (w > 0) & (w < s); s = np.where(ok, w, s); kind = np.where(ok, i + 1, kind)
    return P0 + D * s[:, None], kind
P, KIND = meet(P0); BACK = np.isin(KIND, (0, 1)); order = np.random.default_rng(2).random(len(D)); LOST, SUN, OFF = 3.2, 8.2, 13.2
def build(f):
    f.seconds = 15.; f.done(f.box((.1, 3.6, 1.7), (WALL + .05, 0, .85)), f.STILL, .015); mats = f.material("white", (.8, .8, .78), 0, .8), f.material("black", (.004, .004, .005), 0, .55), f.material("mirror", (.92, .93, .95), 1., .03)
    for (x, y, z), m in zip(BALLS, mats): f.done(f.ball(R, (x, y, z)), m, 0); f.done(f.cylinder(.13, z - R + .04, (x, y, (z - R + .04) / 2)), f.STILL, .015)
    for q, m in ((P0, f.MOVES), (K, f.PIN)): f.done(f.box((.26, .24, .22), q - (.15, 0, 0)), m, .025); f.done(f.cylinder(.07, .05, q - (.01, 0, 0), "x"), f.LINE, .006)
    f.done(f.box((.1, .1, .74), (-1.9, 0, .37)), f.STILL, .01); f.done(f.box((.2, .7, .05), (-1.9, 0, .715)), f.STILL, .01); f.done(f.box((.55, .7, .06), (-1.9, 0, .03)), f.STILL, .015); dots = Picture(f, len(D), 2.2, space=True)
    f.stage((.0, 0, .62), 1.38, high=34, side=-108); f.heading("Infrared|depth fails", "no dots back, no depth", "black swallows them, mirrors send|them away, the sun outshines them"); panel = Picture(f, len(D), 1.6)
    import bpy
    l = bpy.data.lights.new("sun", "SUN"); l.color = (1., .82, .55); l.angle = .02; o = bpy.data.objects.new("sun", l); o.rotation_euler = (.55, -.75, 0); f.scene.collection.objects.link(o); sun = lambda t: ease((t - SUN) / 1.) * (1 - ease((t - OFF) / 1.))
    def sees(t): return BACK & (order > sun(t) * 1.02)
    row(f, ("dots",), (lambda t: f"{sees(t).sum()} of {len(D)}",), lambda t: 2 if sees(t).mean() < .5 else 1, column=250)
    n = np.array([(c[0], c[1], c[2]) for c in BALLS]); near = rainbow((P[:, 0] + .2) / 2.4)
    def pose(t):
        s = sees(t); w = sun(t); l.energy = 9. * w; show = np.where(KIND >= 2, 0, 1.) * (1 - .75 * w); dots.put(P - D * .012, .034 * (show > .0) * (1 - .55 * w), np.array([1., .06, .04]) * (1 - .6 * w)); q = D / D[:, :1]; c = np.where(s[:, None], near, (.02, .026, .036)); panel.put(np.stack([291 - q[:, 1] * 380, 964 - (q[:, 2] + .02) * 380], 1), 10.1, c)
    return pose
if __name__ == "__main__": print(len(D), BACK.sum(), np.bincount(KIND))
