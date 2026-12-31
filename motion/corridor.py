"""The stage of the films about state estimation: a corridor with ten places and three doors, a robot that drives along it, and bars above the places that show how probable each one is."""
from math import pi
import bpy
import numpy as np
from mathutils import Matrix
from motion.light import Wire, ease, glow
from motion.panel import label

YELLOW, GREEN, RED, INK = (1., .66, .08), (.12, .85, .50), (1., .10, .08), (.55, .62, .70)
N, DOORS, W, HIGH, TALL = 10, (1, 3, 7), .62, .74, 1.02      # places, where the doors are, how wide a place is, how high the wall is, how high a bar with the probability 1 is
WALL, FRONT = .30, -.06; X = lambda i: (np.asarray(i, float) - (N - 1) / 2) * W

class Corridor:
    def __init__(s, f):
        s.f = f; f.stage((0, 0, 1.62), 1.15, high=14, side=-90, shift=0, floor=3000); g = f.FLOOR.node_tree.nodes["Principled BSDF"].inputs; g["Roughness"].default_value = .9; g["Specular IOR Level"].default_value = .05
        wall, door = f.material("wall", (.055, .065, .085), 0, .7), f.material("door", (.50, .24, .025), 0, .45); s.ink = f.flat(INK, 1.1); thin = glow(f, (.16, .20, .25), .9)[0]
        f.done(f.box((N * W, .12, HIGH), (0, WALL + .06, HIGH / 2)), wall, .01)
        for i in DOORS: f.done(f.box((.36, .05, .60), (X(i), WALL - .01, .30)), door, .012); f.done(f.ball(.018, (X(i) + .13, WALL - .05, .30)), f.PIN, 0)
        for i in range(N + 1): f.done(f.box((.008, 1.25, .004), (X(i - .5), -.32, .002)), thin, 0).visible_shadow = False
        for i in range(N): s.tag(str(i), (X(i), -.80, .07), .16)
    def tag(s, text, at, size=.12, colour=None): o = label(s.f, text, at, size, s.f.flat(colour, 1.6) if colour else s.ink); o.rotation_euler = (pi / 2, 0, 0); return o
    def robot(s):
        """Returns put(place): the robot stands there; its wheels turn as it drives."""
        f = s.f; b = [f.done(f.box((.36, .26, .13), (0, 0, .135)), f.MOVES, .03), f.done(f.cylinder(.035, .12, (.0, 0, .25)), f.PIN, .004), f.done(f.box((.11, .09, .075), (0, .01, .33)), f.LINE, .015)]; g = f.group(*b); wheels = []
        for x in (-.11, .11): w = f.group(f.done(f.cylinder(.08, .05, (0, 0, 0), "y"), f.LINE, .008), f.done(f.cylinder(.045, .054, (0, 0, 0), "y"), f.PIN, .004), f.done(f.box((.075, .058, .014), (0, 0, 0)), f.LINE, 0)); wheels.append((x, w))
        def put(i):
            x = float(X(i)); g.matrix_world = Matrix.Translation((x, FRONT, 0))
            for dx, w in wheels: w.matrix_world = Matrix.Translation((x + dx, FRONT - .14, .08)) @ Matrix.Rotation(x / .08, 4, "Y")
        return put
    def bars(s, colour, wide=.34, y=WALL + .06, text=None):
        """Returns put(heights, places, how much of the names is seen, texts): bars on top of the wall with their values above."""
        f = s.f; m = glow(f, colour, 1.25)[0]; B = [f.done(f.box((1, 1, 1)), m, 0) for _ in range(N)]; T = [s.tag("", (0, 0, 0), .125, text or colour) for _ in range(N)]
        for b in B: b.visible_shadow = False
        def put(h, at=range(N), names=1., words=None, seen=1.):
            for i, (b, o) in enumerate(zip(B, T)):
                z = max(.006 * names, float(h[i]) * TALL) * seen; b.hide_render = bool(z < .0004); z = max(z, .0004); b.matrix_world = Matrix.Translation((float(X(at[i])), y, HIGH + z / 2)) @ Matrix.Diagonal((wide, .10, z, 1)); o.hide_render = bool(names * seen < .02)
                if not o.hide_render: o.data.body = words[i] if words else short(h[i]); k = names * seen; o.scale = (k, k, k); o.location = (float(X(at[i])), y - .1, HIGH + z + .125)
        return put
    def frame(s, colour):
        """A glowing frame on the wall behind the robot: what the sensor sees. Returns put(place, how much)."""
        w = Wire(s.f, 4, glow(s.f, colour, 2.)[0], .014, True)
        def put(i, k):
            if k < .01: return w.hide()
            x, a, z = float(X(i)), .25 * k, .33 * k; w.put([(x + u * a, WALL - .08, .34 + v * z) for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
        return put
def short(p): return "0" if p == 0 else f"{p:.1f}" if abs(p * 10 - round(p * 10)) < 1e-8 else f"{p:.3f}"
