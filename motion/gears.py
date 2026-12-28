"""Gears with real involute teeth, so that they mesh without cutting into each other."""
from math import acos, cos, pi, radians, sin, tan, tau
import bpy
import numpy as np
from motion.teeth import bevel
PRESSURE = radians(20)
_inv = lambda a: tan(a) - a

def outline(teeth, module, inner=False, play=.02, steps=10):
    """The edge of a gear as points; a tooth points along x. inner: the shape to cut out of a ring to get an inner gear."""
    r = teeth * module / 2; base = r * cos(PRESSURE); top, foot = r + module * (1.25 if inner else 1), r - module * (1 if inner else 1.25); P = []
    def half(q): return pi / (2 * teeth) + (play if inner else -play) * module / r + _inv(PRESSURE) - _inv(acos(min(1., base / max(q, base))))
    R = [foot] + [max(foot, base) + (top - max(foot, base)) * (i / steps) for i in range(steps + 1)]; R = [q for i, q in enumerate(R) if i == 0 or q > R[i - 1] + 1e-6]
    for k in range(teeth):
        c = tau * k / teeth; P += [(q * cos(c - half(q)), q * sin(c - half(q))) for q in R] + [(q * cos(c + half(q)), q * sin(c + half(q))) for q in reversed(R)]
    return P

def solid(f, points, depth, name="gear"):
    """The outline as a body of this depth around z = 0."""
    n = len(points); V = [(x, y, z) for z in (-depth / 2, depth / 2) for x, y in points]; F = [tuple(reversed(range(n))), tuple(range(n, 2 * n))] + [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
    m = bpy.data.meshes.new(name); m.from_pydata(V, [], F); m.validate(); o = bpy.data.objects.new(name, m); f.scene.collection.objects.link(o); return o

def gear(f, teeth, module, depth, bore, colour, holes=0, mark=True):
    """A gear around z, with a bore, holes to make it lighter and a mark on the tooth at angle 0. Returns a list of parts."""
    r = teeth * module / 2; o = solid(f, outline(teeth, module), depth); cuts = [f.cylinder(bore, depth * 3)]
    if holes: q = (r - 1.25 * module + bore) / 2; w = min((r - 1.25 * module - bore) * .30, q * sin(pi / holes) * .68); cuts += [f.cylinder(w, depth * 3, (q * cos(tau * (k + .5) / holes), q * sin(tau * (k + .5) / holes), 0)) for k in range(holes)]
    parts = [f.done(f.cut(o, *cuts), colour, .008)]
    if mark: parts.append(f.done(f.cylinder(module * .28, .02, (r - 1.9 * module, 0, depth / 2 + .005)), f.PIN, 0))
    return parts

def ring(f, teeth, module, depth, outer, colour):
    """An inner gear; a gap points along x."""
    return f.done(f.cut(f.cylinder(outer, depth, corners=192), solid(f, outline(teeth, module, True), depth * 3)), colour, .008)

def rack(f, teeth, module, depth, back, colour):
    """A straight gear along x, teeth upwards, pitch line at y = 0, a gap at x = 0."""
    p, P = pi * module, []
    for k in range(-teeth // 2, teeth - teeth // 2): c = (k + .5) * p; a, b = p / 4 - .02 * module + 1.25 * module * tan(PRESSURE), p / 4 - .02 * module - module * tan(PRESSURE); P += [(c - a, -1.25 * module), (c - b, module), (c + b, module), (c + a, -1.25 * module)]
    P += [(P[-1][0] + .1, -1.25 * module), (P[-1][0] + .1, -back), (P[0][0] - .1, -back), (P[0][0] - .1, -1.25 * module)]; return f.done(solid(f, list(reversed(P)), depth, "rack"), colour, .008)

def loft(f, layers, name="loft", flat=False):
    """A body from layers of points, from the bottom to the top, each with as many points as the others and closed by a lid around its middle on the axis (the last point of the layer). flat: the lids are single surfaces, needed if teeth are undercut."""
    n = len(layers[0]) - 1; V = [tuple(map(float, p)) for l in layers for p in l]; F = []
    for s in range(len(layers) - 1): a, b = s * (n + 1), (s + 1) * (n + 1); F += [t for i in range(n) for t in ((a + i, a + (i + 1) % n, b + (i + 1) % n), (a + i, b + (i + 1) % n, b + i))]
    e = (len(layers) - 1) * (n + 1); F += [tuple(reversed(range(n))), tuple(range(e, e + n))] if flat else [(n, (i + 1) % n, i) for i in range(n)] + [(e + n, e + i, e + (i + 1) % n) for i in range(n)]
    if flat: V = [p for i, p in enumerate(V) if i % (n + 1) < n]; F = [tuple(i - i // (n + 1) for i in t) for t in F]
    m = bpy.data.meshes.new(name); m.from_pydata(V, [], F); m.validate(); o = bpy.data.objects.new(name, m); f.scene.collection.objects.link(o); return o

def bevel_gear(f, teeth, other, module, width, bore, colour, holes=0):
    """A bevel gear around z with the apex at the origin; a tooth is at angle 0. width: length of the teeth. Its partner stands at 90 degrees."""
    E, foot = bevel(teeth, other); R = module * (teeth ** 2 + other ** 2) ** .5 / 2; lay = lambda q: [(q * sin(a) * cos(b), q * sin(a) * sin(b), q * cos(a)) for a, b in E] + [(0, 0, q * cos(foot))]
    disc = lambda q: [(.95 * q * sin(foot) * cos(b), .95 * q * sin(foot) * sin(b), q * cos(foot)) for a, b in E] + [(0, 0, q * cos(foot))]
    o = loft(f, [disc(R - width), lay(R - width), lay(R), disc(R)], "bevel", True); cuts = [f.cylinder(bore, 6)]; edge = (R - width) * sin(foot)
    if holes: q = (edge + bore) / 2; w = (edge - bore) * .3; cuts += [f.cylinder(w, 6, (q * cos(tau * k / holes), q * sin(tau * k / holes), 0)) for k in range(holes)]
    return f.group(f.done(f.cut(o, *cuts), colour, 0), f.done(f.cylinder(module * .28, .02, ((edge - 1.1 * module) * cos(pi / teeth), (edge - 1.1 * module) * sin(pi / teeth), (R - width) * cos(foot) - .005)), f.PIN, 0))

def worm(f, w, length, colour, around=64):
    """The worm w (motion.teeth.Worm) around x. Its points lie along the thread, so its edges are clean."""
    n = int(length / w.pitch * around); L = []
    for i in range(n + 1):
        x = (i - n / 2) * w.pitch / around; end = max(0., min(1., (length / 2 - abs(x)) / (w.pitch * .5))); a = tau * np.arange(around) / around; q = w.foot + (w.surface(x - w.pitch * a / tau) - w.foot) * end; L.append([(x, r * cos(b), r * sin(b)) for r, b in zip(q, a)] + [(x, 0, 0)])
    return f.done(loft(f, L, "worm"), colour, 0)

def worm_wheel(f, w, depth, bore, colour, holes=0):
    """The wheel for the worm w, around z."""
    o = loft(f, [[(x, y, z) for x, y in P] + [(0, 0, z)] for z, P in w.wheel(depth)], "wheel", True); r = w.m * w.z / 2 - 1.6 * w.m; q = (r + bore) / 2; cuts = [f.cylinder(bore, depth * 3)]
    if holes: s = min((r - bore) * .3, q * sin(pi / holes) * .68); cuts += [f.cylinder(s, depth * 3, (q * cos(tau * (k + .5) / holes), q * sin(tau * (k + .5) / holes), 0)) for k in range(holes)]
    return f.done(f.cut(o, *cuts), colour, 0)

def band(f, depth, n, colour, name="band"):
    """A closed band with n points outside and n inside whose shape can change: returns the object and shape(outside, inside)."""
    F = []
    for i in range(n): j = (i + 1) % n; F += [(i, j, n + j, n + i), (2 * n + j, 2 * n + i, 3 * n + i, 3 * n + j), (n + i, n + j, 3 * n + j, 3 * n + i), (j, i, 2 * n + i, 2 * n + j)]
    m = bpy.data.meshes.new(name); m.from_pydata([(0, 0, 0)] * (4 * n), [], F); o = bpy.data.objects.new(name, m); f.scene.collection.objects.link(o)      # outside below, outside above, inside below, inside above
    def shape(out, ins): m.vertices.foreach_set("co", np.concatenate([np.c_[P, np.full(n, z)] for P in (out, ins) for z in (-depth / 2, depth / 2)]).astype(np.float32).ravel()); m.update()
    return o, shape
