"""Encoder: a disc with lines and two readers. Every change is one step; which reader changes first tells the direction. Then a disc whose pattern (Gray code) names every angle."""
from math import cos, pi, radians, sin, tau
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, YELLOW, WHITE, ease, glow, line
from motion.panel import Signal

N, R, C = 20, 1.02, (0, 0, 1.2); PER = 360 / N; HA, HB = 90., 90. - 2 * PER - PER / 4; TRACKS, SECT = 4, 16; SWITCH = 9.6      # reader B stands a quarter of a line farther
def angle1(t): return 75 * ease((t - .6) / 4.2) - 48 * ease((t - 5.4) / 3.2) - 27 * ease((t - 15.6) / .1)
def light(a): return ((a % PER) / PER) < .5      # white or dark under a reader at this place of the disc
def read(t): d = angle1(t); return light(HA - d - .5), light(HB - d - .5)
def build(f):
    f.seconds = 16.; T = np.arange(0, 16.02, .004); A, B = np.array([read(t) for t in T]).T; ch = np.zeros(len(T), int); order = {(0, 0): 0, (0, 1): 1, (1, 1): 2, (1, 0): 3}; code = np.array([order[(int(a), int(b))] for a, b in zip(A, B)]); d = (np.diff(code) + 1) % 4 - 1; ch[1:] = np.cumsum(d); ch = ch * (1 if ch[int(4.9 / .004)] > 0 else -1)
    dark, bright = f.material("dark", (.012, .013, .016), 0, .5), f.material("bright", (.82, .83, .85), .0, .5)
    def sectors(r0, r1, pieces, y):
        import bpy; V, F = [], []
        for a0, a1 in pieces:
            n = max(2, int((a1 - a0) / 2) + 1); k = len(V)
            for q in np.radians(np.linspace(a0, a1, n)): V += [(r0 * cos(q), y, r0 * sin(q)), (r1 * cos(q), y, r1 * sin(q))]
            F += [(k + 2 * j, k + 2 * j + 1, k + 2 * j + 3, k + 2 * j + 2) for j in range(n - 1)]
        m = bpy.data.meshes.new("lines"); m.from_pydata(V, [], F); m.materials.append(dark); o = bpy.data.objects.new("lines", m); f.scene.collection.objects.link(o); return o
    gray = lambda s: s ^ (s >> 1); rings = [(.92 - .17 * k, .92 - .17 * k - .15) for k in range(TRACKS)]
    one = f.group(f.done(f.cylinder(R, .07, axis="y"), bright, .01), sectors(.66, .97, [(k * PER + PER / 2, (k + 1) * PER) for k in range(N)], -.0365), f.done(f.cylinder(.2, .14, axis="y"), f.MOVES, .015))
    two = f.group(f.done(f.cylinder(R, .07, axis="y"), bright, .01), *[sectors(b, a, [(360 / SECT * s, 360 / SECT * (s + 1)) for s in range(SECT) if not gray(s) >> (TRACKS - 1 - k) & 1], -.0365) for k, (a, b) in enumerate(rings)], f.done(f.cylinder(.2, .14, axis="y"), f.MOVES, .015))
    f.done(f.cylinder(.09, .5, (0, .1, C[2]), "y"), f.PIN, .01); f.done(f.box((.3, .2, C[2]), (0, .3, C[2] / 2)), f.STILL, .02); f.done(f.box((1.4, .7, .08), (0, .25, .04)), f.STILL, .02)
    def reader(x, z, colour, r=.055): m, _ = glow(f, colour, 1); o = f.done(f.cylinder(r, .05, (x, -.12, z), "y"), m, 0); return o, m.node_tree.nodes["Emission"].inputs[1]
    pos = lambda a, r=.815: (r * cos(radians(a)), C[2] + r * sin(radians(a))); ra, rb = reader(*pos(HA), BLUE), reader(*pos(HB), YELLOW); G = [reader(0, C[2] + (a + b) / 2, BLUE, .05) for a, b in rings]
    f.stage((0, 0, 1.12), 1.02, high=12, side=-76); f.heading("Encoder", "counting lines measures an angle", "reader A or B first?|That is the direction")
    phase = lambda t: 0 if t < SWITCH else 1; n1 = lambda t: int(ch[min(len(T) - 1, round(t / .004))]); a2 = lambda t: 11.25 + 22.5 * 5 * ease((t - 10.4) / 3.) - 22.5 * 3 * ease((t - 13.6) / 1.6)
    def sector(t): return int(((90 - a2(t)) % 360) // 22.5)
    bits = lambda t: "".join(str(gray(sector(t)) >> (TRACKS - 1 - k) & 1) for k in range(TRACKS))
    line(f, "count", lambda t: f"{n1(t)}" if not phase(t) else "none needed", lambda t: 1 - phase(t), 280); line(f, "code", lambda t: bits(t) if phase(t) else "...", phase, 280); line(f, "angle", lambda t: (f"{n1(t) * PER / 4:.1f}°" if not phase(t) else f"{sector(t) * 22.5:.1f}°").replace("-", "\u2212"), lambda t: 1, 280)
    sa, sb = Signal(f, 260, BLUE), Signal(f, 260, YELLOW)
    def pose(t):
        p = phase(t); s = ease((t - SWITCH + .3) / .3) * (1 - ease((t - 15.6) / .35)); s1 = 1 - ease((t - SWITCH + .6) / .3) * (1 - ease((t - 15.65) / .3))
        for g, a, k in ((one, angle1(t), s1), (two, a2(t), s)): k = max(k, 1e-4); g.matrix_world = Matrix.Translation(C) @ Matrix.Rotation(-radians(a), 4, "Y") @ Matrix.Diagonal((k, k, k, 1)); [setattr(o, "hide_render", k < .01) for o in g.children]
        a, b = read(t); ra[1].default_value, rb[1].default_value = 5. if a else .15, 5. if b else .15
        for o in (ra[0], rb[0]): o.hide_render = s1 < .5
        for k, (o, q) in enumerate(G): o.hide_render = s < .5; q.default_value = 5. if bits(t)[k] == "1" else .15
        X = np.linspace(0, 1, 260); past = np.clip(((t - 3 * (1 - X)) / .004).round().astype(int), 0, len(T) - 1); vis = s1 > .5 and t < SWITCH - .4
        for q, v, y in ((sa, A, 930), (sb, B, 1020)): q.o.hide_render = not vis; q.put(96 + 560 * X, y - 52 * v[past])
    return pose
