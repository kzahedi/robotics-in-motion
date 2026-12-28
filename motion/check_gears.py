"""blender -b --factory-startup -P motion/check_gears.py: do the teeth cut into each other while they turn? Prints the deepest cut, in parts of the module."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from math import cos, pi, sin, tau
import numpy as np
from motion.gears import outline

def turn(P, a, x=0., y=0.): c, s = cos(a), sin(a); return P @ np.array([[c, s], [-s, c]]) + (x, y)
def inside(P, Q):
    x, y = P.T[:, :, None]; a, b = Q, np.roll(Q, -1, 0); up = (a[:, 1] > y) != (b[:, 1] > y); d = np.where(b[:, 1] == a[:, 1], 1e-12, b[:, 1] - a[:, 1]); return (up & (x < (b[:, 0] - a[:, 0]) * (y - a[:, 1]) / d + a[:, 0])).sum(1) % 2 == 1
def far(P, Q):
    a = Q; e = np.roll(Q, -1, 0) - a; t = np.clip(((P[:, None] - a) * e).sum(2) / np.maximum((e ** 2).sum(1), 1e-12), 0, 1); return np.linalg.norm(P[:, None] - a - t[..., None] * e, axis=2).min(1)
def deepest(P, Q, flip=False):
    I = inside(P, Q) != flip; return far(P[I], Q).max() if I.any() else 0.
G = lambda z, inner=False: np.array(outline(z, 1., inner))
def pair(a, b):
    A, B, d, w = G(a), G(b), (a + b) / 2, 0.
    for q in np.linspace(0, tau / a, 40): P, Q = turn(A, q), turn(B, pi + pi / b - q * a / b, d); w = max(w, deepest(P, Q), deepest(Q, P))
    return w
def planet(p, r):
    A, R, d, w = G(p), G(r, True), (r - p) / 2, 0.
    for c in np.linspace(0, tau / r, 40): P = turn(A, pi + pi / p + c * (1 - r / p), d * cos(c), d * sin(c)); w = max(w, deepest(P, turn(R, pi / r), True))
    return w
def rack(z):
    A, w, h = G(z), 0., z / 2
    for q in np.linspace(0, tau / z, 40):
        P = turn(A, -pi / 2 + q); x, y = (P[:, 0] - h * q + pi) % pi, P[:, 1] + h; x = np.minimum(x, pi - x)      # to the middle of the nearest gap
        gap = pi / 4 + .02 + y * np.tan(np.radians(20)); I = (y < 1) & (y > -1.25); w = max(w, ((x - gap)[I] * cos(np.radians(20))).max(initial=0.), (-1.25 - y).max())
    return w
print(f"spur 12:24 {pair(12, 24):.3f}  sun and planet 12:12 {pair(12, 12):.3f}  planet in ring 12:36 {planet(12, 36):.3f}  rack and 16 {rack(16):.3f}   wrong on purpose {deepest(turn(G(12), 0), turn(G(24), pi, 18)):.3f}")
