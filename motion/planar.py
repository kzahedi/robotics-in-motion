"""The stage of the films about kinematics: a grid of 100 mm, a planar arm on a post, and lines, arrows and names that lie in the plane of the arm. Lengths are in millimetres."""
from math import cos, pi, radians, sin
import bpy
import numpy as np
from mathutils import Matrix, Vector
from motion.equation import BLUE, GREY, WHITE
from motion.light import Ray, Wire, ease, glow
from motion.panel import label

ORANGE, YELLOW, GREEN, RED = (1., .27, .05), (1., .66, .08), (.12, .85, .50), (1., .10, .08); COLOUR = (ORANGE, YELLOW, GREEN); INK = (.55, .62, .70)
K, H, HIGH, WIDE = .0036, .95, 12, 1.06; NEAR = Vector((.52, 0, 1.55)); EYE = NEAR + Vector((0, -cos(radians(HIGH)), sin(radians(HIGH)))) * 10.2 * WIDE      # how long a millimetre is drawn, how high the base is, the camera
def P(x, y, front=0.):
    """A place of the plane; in front of the arm (or behind it) it stays on the line of sight, so that it covers the right place."""
    p = Vector((x * K, 0, H + y * K)); return tuple(p + (EYE - p) * (front / -EYE.y))
def fk(q, L):
    """The base, the joints and the hand: an array of points."""
    a = np.cumsum(q); return np.array([(0., 0.), *zip(np.cumsum(np.array(L) * np.cos(a)), np.cumsum(np.array(L) * np.sin(a)))])
def jac(q, L): F = fk(q, L); d = F[-1] - F[:-1]; return np.array([-d[:, 1], d[:, 0]])
unit = lambda a: np.array([cos(a), sin(a)])

class Arrow:
    def __init__(s, f, material, r=.014): s.r = r; s.ray = Ray(f, material, r); bpy.ops.mesh.primitive_cone_add(radius1=1, depth=1, vertices=32); s.head = f.done(bpy.context.object, material, 0); s.head.visible_shadow = False
    def put(s, a, b, front=.38):
        """From a to b, both in millimetres."""
        a, b = Vector(P(*a, front)), Vector(P(*b, front)); d = b - a; h = min(s.r * 8, d.length * .6)
        if d.length < .004: return s.hide()
        w = d.normalized(); s.ray.put(a, b - w * h); s.head.hide_render = False; s.head.matrix_world = Matrix.Translation(b - w * h / 2) @ d.to_track_quat("Z", "Y").to_matrix().to_4x4() @ Matrix.Diagonal((s.r * 3, s.r * 3, h, 1))
    def hide(s): s.ray.hide(); s.head.hide_render = True

class Plane:
    def __init__(s, f):
        s.f = f; f.stage(NEAR, WIDE, high=HIGH, side=-90, floor=3000); g = f.FLOOR.node_tree.nodes["Principled BSDF"].inputs; g["Roughness"].default_value = .9; g["Specular IOR Level"].default_value = .05
        f.done(f.box((.62, .5, .08), (0, .14, .04)), f.STILL, .02); f.done(f.box((.22, .2, H + .02), (0, .20, H / 2)), f.STILL, .02); f.done(f.cylinder(.14, .2, (0, .16, H), "y"), f.STILL, .01)
        thin, axis, s.ink = s.shine((.16, .20, .25), .55), s.shine(INK, .9), f.flat(INK, 1.1)
        for k in range(8): Ray(f, thin, .0035).put(P(100 * k, 0, -.34), P(100 * k, 700, -.34)); Ray(f, thin, .0035).put(P(0, 100 * k, -.34), P(700, 100 * k, -.34))
        Ray(f, axis, .008).put(P(0, 0, -.33), P(720, 0, -.33)); Ray(f, axis, .008).put(P(0, 0, -.33), P(0, 740, -.33))
        for k in (200, 400, 600): s.tag(str(k), (k, -28), .085, front=-.33); s.tag(str(k), (-42, k), .085, front=-.33)
        s.tag("x", (712, 26), front=-.33); s.tag("y", (24, 640), front=-.33)
    def shine(s, colour, strength=1.8): return glow(s.f, colour, strength)[0]
    def tag(s, text, at=(0, 0), size=.11, colour=None, front=.4): o = label(s.f, text, P(*at, front), size, s.f.flat(colour, 1.6) if colour else s.ink); o.rotation_euler = (pi / 2, 0, 0); return o
    def name(s, o, at, k=1., front=.4):
        """Puts a name; k from 0 to 1 is its size."""
        o.hide_render = bool(k < .01)
        if k >= .01: o.location = P(*at, front); o.scale = (k, k, k)
    def dot(s, colour, r=.055): o = s.f.done(s.f.ball(r), s.shine(colour, 2.), 0); o.visible_shadow = False; return o
    def ball(s, o, at, k=1., front=.36):
        o.hide_render = bool(k < .01)
        if k >= .01: o.matrix_world = Matrix.Translation(P(*at, front)) @ Matrix.Diagonal((k, k, k, 1))
    def ring(s, w, at, r, k=1., front=.42):
        if k < .01: return w.hide()
        w.put([P(at[0] + r * k * cos(b), at[1] + r * k * sin(b), front) for b in np.arange(48) * 2 * pi / 48])
    def arc(s, w, at, r, a0, a1, front=.30): w.put([P(at[0] + r * cos(b), at[1] + r * sin(b), front) for b in np.linspace(a0, a1, 25)])
    def arm(s, L, alpha=1.):
        """An arm; the last link ends in a small gripper. Returns put(angles, how much of it is seen)."""
        f, G, n = s.f, [], len(L); ghost = alpha < 1
        for i, l in enumerate(L):
            end = i == n - 1; l *= K; w = l - (.10 if end else 0); m = f.material("link", COLOUR[i] if ghost else ((.90, .20, .02), (.93, .50, .04), (.03, .50, .26))[i], .2, .32, .4 if ghost else 0.); b = f.join(f.box((w, .09, .13), (w / 2, 0, 0)), f.cylinder(.105, .09, (0, 0, 0), "y"), *([] if end else [f.cylinder(.085, .09, (l, 0, 0), "y")]))
            parts = [f.done(b, m, .012), f.done(f.cylinder(.045, .13, (0, 0, 0), "y"), m if ghost else f.PIN, .005)] + ([f.done(f.box((.14, .07, .03), (l - .05, 0, z * .055)), m if ghost else f.PIN, .006) for z in (1, -1)] if end else []); G.append((f.group(*parts), m.node_tree.nodes["Principled BSDF"].inputs["Alpha"], parts))
        def put(q, seen=1.):
            F = fk(q, L)
            for i, (g, x, parts) in enumerate(G):
                g.matrix_world = Matrix.Translation(P(*F[i], .10 * i - (.02 if ghost else 0))) @ Matrix.Rotation(-sum(q[:i + 1]), 4, "Y"); x.default_value = max(.02, seen * alpha)
                for o in parts: o.hide_render = seen < .02
        return put
