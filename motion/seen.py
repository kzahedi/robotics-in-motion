"""A small scene for the depth cameras: a head with a nose in front of a wall, and the points that rays from a given place meet."""
import numpy as np
from mathutils import Matrix
WALL, HEAD, NOSE, BASE = 1.75, .46, .12, .95
def balls(x): return ((x, 0., BASE), HEAD), ((x - HEAD - .03, 0., BASE - .04), NOSE)
def meet(p, D, x):
    """The way from p along the unit directions D (n, 3) to the first surface; the head stands at x."""
    p = np.asarray(p, float); s = (WALL - p[0]) / D[:, 0]
    for c, r in balls(x): q = p - np.array(c); b = D @ q; k = b * b - (q @ q - r * r); w = -b - np.sqrt(np.maximum(k, 0)); s = np.where((k > 0) & (w > 1e-6) & (w < s), w, s)
    return s
def sees(p, P, x):
    """Can the place p see the points P?"""
    d = P - np.asarray(p, float); L = np.linalg.norm(d, axis=1); return meet(p, d / L[:, None], x) > L - 1e-3
def build(f):
    """Makes the scene; returns a function that puts the head at x."""
    m = f.material("matt", (.62, .62, .60), 0, .85); f.done(f.box((.1, 2.5, 1.9), (WALL + .05, 0, .95)), f.STILL, .015); g = f.group(f.done(f.ball(HEAD, (0, 0, BASE)), m, 0), f.done(f.ball(NOSE, (-HEAD - .03, 0, BASE - .04)), m, 0), f.done(f.cylinder(.16, .4, (0, 0, .36)), m, .01), f.done(f.cylinder(.34, .16, (0, 0, .08)), m, .04))
    return lambda x: setattr(g, "matrix_world", Matrix.Translation((x, 0, 0)))
