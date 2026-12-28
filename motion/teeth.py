"""Tooth shapes that are calculated and not drawn: bevel gears, worm and worm wheel, harmonic drive. Only numbers, no Blender, so they can be checked quickly."""
import numpy as np
from math import acos, asin, atan, cos, pi, radians, sin, tan, tau
PRESSURE = radians(20)

# ---- Bevel gears: involutes on a sphere. All bevel gears of a pair share one point, the apex.
def cone(teeth, other): return atan(teeth / other)      # half the opening angle of the pitch cone; the two axes are at 90 degrees

def bevel_half(q, teeth, other, play=.02):
    """Half the angle of a tooth, seen from the gear's axis, on the cone with the half opening angle q."""
    d = cone(teeth, other); b = asin(sin(d) * cos(PRESSURE)); inv = lambda x: np.arccos(np.clip(np.cos(x) / cos(b), -1, 1)) / sin(b) - np.arccos(np.clip(tan(b) / np.tan(x), -1, 1))
    return pi / (2 * teeth) - play * 2 / teeth + inv(d) - inv(np.maximum(q, b))

def bevel(teeth, other, steps=10):
    """Directions from the apex along the edge of the gear, as (opening angle, angle around the axis); a tooth is at angle 0. Also the angle of the foot."""
    d = cone(teeth, other); a = 2 * sin(d) / teeth; b = asin(sin(d) * cos(PRESSURE)); foot = d - 1.25 * a; low = max(foot, b); R = np.unique(np.r_[foot, np.linspace(low, d + a, steps + 1)]); h = bevel_half(R, teeth, other)
    return np.array([(q, tau * k / teeth + s) for k in range(teeth) for q, s in [*zip(R, -h), *zip(R[::-1], h[::-1])]]), foot

# ---- Worm along x, wheel around z. The worm's axis is at y = distance.
class Worm:
    """One thread with straight flanks. The wheel is what is left after the turning worm has cut its way through it."""
    def __init__(s, module, teeth, radius): s.m, s.z, s.r = module, teeth, radius; s.pitch = pi * module; s.distance = radius + module * teeth / 2; s.top, s.foot = radius + module, radius - 1.25 * module; s.lead = atan(module / (2 * radius))
    def half(s, q): return s.pitch / 4 - (q - s.r) * tan(PRESSURE)      # half the width of the thread at the distance q from the worm's axis
    def surface(s, u):
        """Distance of the surface from the axis, at u from the middle of the thread."""
        return np.clip(s.r + (s.pitch / 4 - np.abs((u + s.pitch / 2) % s.pitch - s.pitch / 2)) / tan(PRESSURE), s.foot, s.top)
    def depth(s, x, y, z, turned):
        """How deep a point is inside the worm (negative: outside)."""
        q, a = np.hypot(y - s.distance, z), np.arctan2(z, y - s.distance); return s.surface(x - s.pitch * (a - turned) / tau) - q
    def wheel(s, width, slices=17, steps=12, play=.02, fine=900):
        """The edge of the wheel for several z: a list of (z, points)."""
        S = []; r = s.m * s.z / 2
        for z in np.linspace(-width / 2, width / 2, slices):
            low = s.distance - np.sqrt((s.top + .25 * s.m) ** 2 - z * z); high = min(r + 1.3 * s.m, s.distance - np.sqrt((s.foot + .25 * s.m) ** 2 - z * z)); R = np.linspace(low, high, steps)
            c = pi / 2 - pi / s.z + np.arctan2(z, s.r) / s.z; P = c + np.linspace(-.5, .5, fine) * tau / s.z; T = np.linspace(-.45, .45, 260); cut = np.zeros((steps, fine), bool)
            for t in T: A = P + t; cut |= s.depth(R[:, None] * np.cos(A), R[:, None] * np.sin(A), z, s.z * t) > 0
            ok = np.flatnonzero(cut.any(1)); E = np.array([(P[cut[i]].min(), P[cut[i]].max()) for i in ok]); lo, hi = (np.interp(np.arange(steps), ok, E[:, k]) for k in (0, 1)); g = play * s.m / R; lo, hi = lo - g, hi + g
            S.append((z, np.array([(q * cos(a + tau * k / s.z), q * sin(a + tau * k / s.z)) for k in range(s.z) for q, a in [*zip(R, hi), *zip(R[::-1], lo[::-1] + tau / s.z)]])))
        return S

# ---- Harmonic drive: a thin toothed ring (flex) is pressed into an oval and rolls in a stiff ring that has two teeth more.
class Harmonic:
    def __init__(s, module, flex, tip=.72, foot=.95, slope=radians(24), thick=.46): s.m, s.z, s.n = module, flex, flex + 2; s.r = module * flex / 2; s.neutral = s.r - 1.9 * module; s.tip, s.foot, s.slope, s.thick = tip * module, foot * module, slope, thick
    def tooth(s, steps=8):
        """Right flank of a tooth: (half its width, height over the pitch line), from the foot to the tip, with a rounded tip."""
        h = np.linspace(-s.foot, s.tip, steps); w = pi * s.m * s.thick / 2 - h * tan(s.slope); w[-1] -= .10 * s.m; return w, h
    def bend(s, a, turned):
        """What the oval does to the thin ring at the angle a: outwards, sideways, tilt."""
        b = 2 * (a - turned); return s.m * np.cos(b), -s.m / 2 * np.sin(b), 1.5 * s.m / s.neutral * np.sin(b)
    def place(s, a, side, high, turned):
        """Where a point of the thin ring is: a its angle, side and high measured from the neutral line there."""
        u, v, k = s.bend(a, turned); c, d = np.cos(a), np.sin(a); x, y = s.neutral + u + high * np.cos(k) - side * np.sin(k), v + side * np.cos(k) + high * np.sin(k); return np.stack([x * c - y * d, x * d + y * c], -1)
    def back(s, turned): return -turned * 2 / s.z      # the thin ring turns the other way, two teeth per turn
    def flex(s, turned):
        w, h = s.tooth(); H = h + s.r - s.neutral; a = np.repeat(tau * np.arange(s.z) / s.z, 2 * len(w)) + s.back(turned); return s.place(a, np.tile(np.r_[-w, w[::-1]], s.z), np.tile(np.r_[H, H[::-1]], s.z), turned)
    def inside(s, turned, high):
        """A line in the thin ring, as many points as flex()."""
        n = len(s.tooth()[0]) * 2; a = tau * (np.arange(s.z * n) - (n - 1) / 2) / (s.z * n) + s.back(turned); return s.place(a, 0 * a, 0 * a + high, turned)
    def ring(s, steps=12, play=.03):
        """The stiff ring: what a tooth of the thin ring leaves free on its way through."""
        w, h = s.tooth(60); H = h + s.r - s.neutral; T = np.linspace(-pi / 2, pi / 2, 1441); r = s.m * s.n / 2; R = np.linspace(r - .80 * s.m, r + (s.tip / s.m + .2) * s.m, steps); half = np.zeros(steps)
        for t in T:
            for e in (-1, 1):
                p = s.place(np.full(60, s.back(t)), e * w, H, t); q, a = np.hypot(*p.T), np.arctan2(p[:, 1], p[:, 0]); o = np.argsort(q); half = np.maximum(half, np.interp(R, q[o], np.abs(a[o]), left=0, right=0))
        ok = half > 0; half = np.interp(R, R[ok], half[ok]) + play * s.m / R; self_ = tau / s.n; s.land = (self_ - 2 * half) * R / s.m      # width of the ring's teeth in modules
        return np.array([(q * cos(self_ * k + a), q * sin(self_ * k + a)) for k in range(s.n) for q, a in [*zip(R, -half), *zip(R[::-1], half[::-1])]])
