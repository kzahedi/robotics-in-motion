"""python3 motion/check_teeth.py: do the calculated teeth of bevel gears, worm and harmonic drive cut into each other? Deepest cut in parts of the module; the second number is the same with a wrong position on purpose."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
from math import atan, cos, pi, sin, tau
from motion.teeth import Harmonic, Worm, bevel, bevel_half, cone

def inside(P, Q):
    x, y = P.T[:, :, None]; a, b = Q, np.roll(Q, -1, 0); up = (a[:, 1] > y) != (b[:, 1] > y); d = np.where(b[:, 1] == a[:, 1], 1e-12, b[:, 1] - a[:, 1]); return (up & (x < (b[:, 0] - a[:, 0]) * (y - a[:, 1]) / d + a[:, 0])).sum(1) % 2 == 1
def far(P, Q):
    e = np.roll(Q, -1, 0) - Q; t = np.clip(((P[:, None] - Q) * e).sum(2) / np.maximum((e ** 2).sum(1), 1e-12), 0, 1); return np.linalg.norm(P[:, None] - Q - t[..., None] * e, axis=2)
def deepest(P, Q, flip=False): I = inside(P, Q) != flip; return far(P[I], Q).min(1).max() if I.any() else 0.

def bevels(a, b, wrong=0.):
    """Gear a around z, gear b around x, both opening towards the apex: b's axis points to +x, a's to +z, they meet in between."""
    w = 0.; A, _ = bevel(a, b); B, _ = bevel(b, a); m = 2 * sin(cone(a, b)) / a
    def hit(P, z, n, pa, pb):
        q, s = P[:, 0], P[:, 1] + pa; v = np.stack([np.cos(q), np.sin(q) * np.cos(s), np.sin(q) * np.sin(s)]); d = np.arccos(np.clip(v[1], -1, 1)); s2 = np.arctan2(v[2], v[0]) + pb; k = tau / n; s2 = (s2 + k / 2) % k - k / 2; c = cone(n, z); foot = c - 1.25 * m
        cut = (bevel_half(d, n, z) - np.abs(s2)) * np.sin(d); return max(np.where((d < c + m) & (d > foot), cut, 0).max(), np.where(d < foot, foot - d, 0).max(), 0) / m
    for t in np.linspace(0, tau / a, 60): w = max(w, hit(A, a, b, t, -(pi / b + t * a / b) + wrong), hit(B, b, a, pi / b + t * a / b - wrong, -t))
    return w
def worms(W, width, wrong=0.):
    w, near = -9, []
    for t in np.linspace(0, tau / W.z, 60):
        d = max((W.depth(P[:, 0] * cos(t) - P[:, 1] * sin(t), P[:, 0] * sin(t) + P[:, 1] * cos(t), z, W.z * t + wrong)).max() for z, P in S); near.append(d); w = max(w, d)
    return max(w, 0) / W.m, -min(near) / W.m
def harmonic(h, wrong=0.):
    R = h.ring(); w = 0; n = []
    for t in np.linspace(0, pi / 2, 25):
        F = h.flex(t); c, s = cos(wrong), sin(wrong); F = F @ np.array([[c, s], [-s, c]]); w = max(w, deepest(F, R, True), deepest(R, F)); d = far(F, R).min(1) < .06 * h.m; n.append(len(set(np.flatnonzero(d) // 16)))
    return w / h.m, min(n)
if __name__ == "__main__":
    print(f"bevel 12:24     {bevels(12, 24):.3f}   wrong {bevels(12, 24, pi / 24):.3f}")
    W = Worm(.1, 36, .5); S = W.wheel(.5); a, near = worms(W, .5); print(f"worm 1:36       {a:.3f}   wrong {worms(W, .5, pi)[0]:.3f}   largest gap {near:.3f}   lead angle {np.degrees(W.lead):.1f} degrees")
    H = Harmonic(3.5 / 42, 40); a, n = harmonic(H); print(f"harmonic 40:42  {a:.3f}   wrong {harmonic(H, pi / 42)[0]:.3f}   teeth in contact {n}   width of ring teeth, inside to outside {np.round(H.land, 2)}")
