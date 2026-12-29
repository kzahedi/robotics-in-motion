"""Drawings that stand in front of the camera like the words: signals as lines, and pictures made of dots. Places are in pixels of a picture of 1920 x 1080."""
import bpy
import numpy as np
from motion.look import SIZE
from motion.light import glow
U = .6 / SIZE[0]
def place(f, x, y): return ((np.asarray(x, float) - SIZE[0] / 2) * U + f.shift * .6, (SIZE[1] / 2 - np.asarray(y, float)) * U)

class Signal:
    """A line with n points that can be set again for every picture."""
    def __init__(s, f, n, colour, px=4, strength=1.6):
        c = bpy.data.curves.new("signal", "CURVE"); c.dimensions = "3D"; c.bevel_depth = px / 2 * U; c.bevel_resolution = 2; s.p = c.splines.new("POLY"); s.p.points.add(n - 1); s.f = f; c.materials.append(glow(f, colour, strength)[0]); s.o = bpy.data.objects.new("signal", c); f.scene.collection.objects.link(s.o); s.o.parent = f.camera; s.o.visible_shadow = False
    def put(s, x, y): X, Y = place(s.f, x, y); s.p.points.foreach_set("co", np.stack([X, Y, 0 * X - 1, 0 * X + 1], -1).astype(np.float32).ravel()); s.p.id_data.update_tag()

class Picture:
    """n square dots, each with its own place, size and colour. space: in the scene instead of in front of the camera (then the places are points in space and the sizes are lengths). sides: how bright the sides are, compared with the top."""
    def __init__(s, f, n, strength=1.5, space=False, sides=1.):
        s.f, s.n, s.space = f, n, space; q = np.arange(n)[:, None] * (8 if space else 4); F = (q[:, None] + np.array([[0, 1, 2, 3], [4, 7, 6, 5], [0, 4, 5, 1], [1, 5, 6, 2], [2, 6, 7, 3], [3, 7, 4, 0]])).reshape(-1, 4) if space else q + np.arange(4); s.k = 8 if space else 4
        s.V = np.array([(x, y, z) for z in (-1, 1) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))], float) / 2 if space else np.array([(-1, -1, 0), (1, -1, 0), (1, 1, 0), (-1, 1, 0)], float) / 2
        m = bpy.data.meshes.new("picture"); m.from_pydata([(0, 0, 0)] * (n * s.k), [], F.tolist()); s.c = m.attributes.new("tint", "FLOAT_COLOR", "POINT"); mat = bpy.data.materials.new("picture"); mat.use_nodes = True; t = mat.node_tree; t.nodes.clear(); a, e, o = (t.nodes.new("ShaderNode" + w) for w in ("Attribute", "Emission", "OutputMaterial")); a.attribute_name = "tint"; e.inputs[1].default_value = strength; t.links.new(a.outputs["Color"], e.inputs[0]); t.links.new(e.outputs[0], o.inputs[0]); m.materials.append(mat)
        if sides < 1:
            g, x, u, v = (t.nodes.new("ShaderNode" + w) for w in ("NewGeometry", "SeparateXYZ", "Math", "MapRange")); u.operation = "ABSOLUTE"; v.inputs["To Min"].default_value = sides * strength; v.inputs["To Max"].default_value = strength
            t.links.new(g.outputs["True Normal"], x.inputs[0]); t.links.new(x.outputs["Z"], u.inputs[0]); t.links.new(u.outputs[0], v.inputs["Value"]); t.links.new(v.outputs["Result"], e.inputs[1])
        s.m = m; s.o = bpy.data.objects.new("picture", m); f.scene.collection.objects.link(s.o); s.o.visible_shadow = False
        if not space: s.o.parent = f.camera
    def put(s, P, size, colour):
        P = np.asarray(P, float); z = np.broadcast_to(np.asarray(size, float), (s.n,))
        if s.space: Q = P[:, None] + s.V[None] * z[:, None, None]
        else: X, Y = place(s.f, P[:, 0], P[:, 1]); Q = np.stack([X, Y, 0 * X - 1], -1)[:, None] + s.V[None] * (z * U)[:, None, None]
        C = np.concatenate([np.broadcast_to(np.asarray(colour, float), (s.n, 3)), np.ones((s.n, 1))], 1); s.m.vertices.foreach_set("co", Q.astype(np.float32).ravel()); s.c.data.foreach_set("color", np.repeat(C, s.k, 0).astype(np.float32).ravel()); s.m.update(); s.o.hide_render = not (z > 0).any()

def rainbow(u):
    """Near is warm, far is cold."""
    u = np.clip(np.asarray(u, float), 0, 1); T = np.array([(1., .10, .02), (1., .55, .03), (.55, .85, .10), (.05, .70, .65), (.03, .25, .90), (.10, .05, .45)]); return np.stack([np.interp(u, np.linspace(0, 1, 6), T[:, k]) for k in range(3)], -1)

def row(f, names, texts, state, part=lambda t: 0, column=250):
    """A line with a live value whose name can change from part to part of the film. names, texts: one for each part (texts are functions of t); part(t): its number; state(t): 0 waiting, 1 right (blue), 2 wrong (orange)."""
    y = f.row; f.row += 66; (a, ca), (b, cb) = f.word(96, y, "", 44, (.5, .5, .5), True), f.word(column, y, "", 44, (1, 1, 1)); grey = tuple(q * (.6 if f.look == "dark" else 2.5) for q in f.L["words"][:3]); right = (.10, .68, .88) if f.look == "dark" else tuple(f.L["accent"][:3])
    def update(t):
        i = part(t); a.data.body, b.data.body = names[i], texts[i](t)
        for q in (ca, cb): q[0].default_value = (*(grey, right, (1., .22, .04))[state(t)], 1)
    f.updates.append(update)
def number(v, unit="", digits=0): return (f"{v:.{digits}f}" if abs(v) >= .5 * 10 ** -digits else f"{0:.{digits}f}").replace("-", "\u2212") + unit

def label(f, text, at, size, material, turn=0.):
    """A word that lies in the scene, readable from above. turn: degrees around the vertical. Returns the object."""
    import os
    from math import radians
    from motion.look import FONTS
    c = bpy.data.curves.new("label", "FONT"); c.font = bpy.data.fonts.get("Inter.woff2") or bpy.data.fonts.load(os.path.join(FONTS, "Inter.woff2")); c.body = text; c.size = size; c.align_x = "CENTER"; c.align_y = "CENTER"; c.materials.append(material); o = bpy.data.objects.new("label", c); f.scene.collection.objects.link(o); o.location = at; o.rotation_euler = (0, 0, radians(turn)); o.visible_shadow = False; return o
