"""What the films about laser, LIDAR and cameras share: rays that can grow, glowing dots, half-transparent parts, and rays that are reflected."""
from math import hypot
import bpy
from mathutils import Matrix, Vector
from motion.waves import BLUE, ORANGE, PINK, YELLOW, line      # the colours and the live lines are the same as in the films about sound

RED, GREEN, WHITE = (1., .03, .02), (.05, .85, .25), (.9, .95, 1.)
HIDE = Matrix.Diagonal((0, 0, 0, 1))
ease = lambda u: (lambda x: x * x * (3 - 2 * x))(min(1., max(0., u)))

def glow(f, colour, strength=3., alpha=1.):
    """A material that shines; alpha below 1 lets the background through. Returns it and a function to change alpha."""
    m = bpy.data.materials.new("glow"); m.use_nodes = True; t = m.node_tree; t.nodes.clear(); e, o = t.nodes.new("ShaderNodeEmission"), t.nodes.new("ShaderNodeOutputMaterial"); e.inputs[0].default_value = (*colour, 1); e.inputs[1].default_value = strength
    if alpha >= 1: t.links.new(e.outputs[0], o.inputs[0]); return m, None
    x, r = t.nodes.new("ShaderNodeMixShader"), t.nodes.new("ShaderNodeBsdfTransparent"); x.inputs[0].default_value = alpha; t.links.new(r.outputs[0], x.inputs[1]); t.links.new(e.outputs[0], x.inputs[2]); t.links.new(x.outputs[0], o.inputs[0]); m.surface_render_method = "BLENDED"
    return m, lambda a: setattr(x.inputs[0], "default_value", a)

def glass(f, colour=(.5, .8, .9), alpha=.22):
    m = f.material("glass", colour, .0, .08); m.node_tree.nodes["Principled BSDF"].inputs["Alpha"].default_value = alpha; m.surface_render_method = "BLENDED"; return m

class Ray:
    """A thin glowing line that can be put between any two points."""
    def __init__(s, f, material, r=.012): s.o = f.done(f.cylinder(1, 1, corners=16), material, 0); s.o.visible_shadow = False; s.r = r
    def put(s, a, b):
        a, b = Vector(a), Vector(b); d = b - a; s.o.hide_render = d.length < 1e-4
        if not s.o.hide_render: s.o.matrix_world = Matrix.Translation((a + b) / 2) @ d.to_track_quat("Z", "Y").to_matrix().to_4x4() @ Matrix.Diagonal((s.r, s.r, d.length, 1))
    def hide(s): s.o.hide_render = True
    def piece(s, path, a, b):
        """The part of a straight path (two points) between the ways a and b from its start."""
        p, q = Vector(path[0]), Vector(path[1]); L = (q - p).length; a, b = max(0, min(L, a)), max(0, min(L, b)); w = (q - p) / L; s.put(p + w * a, p + w * b)

class Wire:
    """A line through n points in space that can be set again for every picture."""
    def __init__(s, f, n, material, r=.012, closed=False):
        c = bpy.data.curves.new("wire", "CURVE"); c.dimensions = "3D"; c.bevel_depth = r; c.bevel_resolution = 3; s.p = c.splines.new("POLY"); s.p.points.add(n - 1); s.p.use_cyclic_u = closed; c.materials.append(material); s.c = c; s.o = bpy.data.objects.new("wire", c); f.scene.collection.objects.link(s.o); s.o.visible_shadow = False
    def put(s, P): import numpy as np; P = np.asarray(P, float); s.p.points.foreach_set("co", np.concatenate([P, np.ones((len(P), 1))], 1).astype(np.float32).ravel()); s.c.update_tag(); s.o.hide_render = False
    def hide(s): s.o.hide_render = True

class Dots:
    """Many small dots in one mesh; those that are not shown have the size 0. Quick, also for thousands of dots."""
    def __init__(s, f, n, material, r=.03, fine=1):
        import numpy as np
        bpy.ops.mesh.primitive_ico_sphere_add(radius=1, subdivisions=fine); o = bpy.context.object; V = np.array([v.co[:] for v in o.data.vertices]); F = np.array([p.vertices[:] for p in o.data.polygons]); bpy.data.objects.remove(o)
        s.np, s.V, s.r, s.n = np, V, r, n; m = bpy.data.meshes.new("dots"); m.from_pydata([(0, 0, 0)] * (n * len(V)), [], (F[None] + np.arange(n)[:, None, None] * len(V)).reshape(-1, 3).tolist()); m.materials.append(material); s.m = m; s.o = bpy.data.objects.new("dots", m); f.scene.collection.objects.link(s.o); s.o.visible_shadow = False
    def put(s, P, size=1.):
        """P: n points; size: one number or n numbers, 0 hides a dot."""
        np = s.np; P = np.asarray(P, float).reshape(-1, 3); z = np.zeros(s.n); z[:len(P)] = size; Q = np.zeros((s.n, 3)); Q[:len(P)] = P; s.m.vertices.foreach_set("co", (Q[:, None] + s.V[None] * (z * s.r)[:, None, None]).astype(np.float32).ravel()); s.m.update(); s.o.hide_render = not (z > 0).any()

def hit(p, d, walls):
    """2D: the nearest wall ((x, y), (x, y), kind) that the ray from p in the direction d meets: (way, number) or (None, None)."""
    best = (None, None)
    for i, (a, b, *_) in enumerate(walls):
        ex, ey = b[0] - a[0], b[1] - a[1]; k = d[0] * ey - d[1] * ex
        if abs(k) < 1e-12: continue
        u = ((a[0] - p[0]) * ey - (a[1] - p[1]) * ex) / k; v = ((a[0] - p[0]) * d[1] - (a[1] - p[1]) * d[0]) / k
        if u > 1e-6 and 0 <= v <= 1 and (best[0] is None or u < best[0]): best = u, i
    return best
def bounce(d, a, b):
    ex, ey = b[0] - a[0], b[1] - a[1]; L = hypot(ex, ey); ex, ey = ex / L, ey / L; k = 2 * (d[0] * ex + d[1] * ey); return k * ex - d[0], k * ey - d[1]

def scanner(f, at, r=.2):
    """A LIDAR: a fixed foot and a head that turns. Returns the head; its window looks along +x when the head is not turned."""
    x, y, z = at; f.done(f.cylinder(r * 1.15, z - .13, (x, y, (z - .13) / 2)), f.STILL, .015); h = [f.done(f.cylinder(r, .24, (0, 0, 0)), f.MOVES, .02), f.done(f.box((.05, r * 1.1, .12), (r * .93, 0, 0)), f.LINE, .008)]; g = f.group(*h); g.matrix_world = Matrix.Translation(at); return g
