"""Equations and matrices in front of the camera, for the films about algorithms. Everything has a time at which it comes and goes, softly. Places are in pixels of a picture of 1920 x 1080.

A line is a list of pieces (text, colour). A text can be a function of the time; then the third entry is the longest text, which keeps its place free. A colour can be a function of the time too."""
import os
import bpy
from motion.light import ease
from motion.look import FONTS, SIZE

WHITE, GREY, BLUE = (.95, .97, 1.), (.46, .51, .57), (.10, .68, .88)
U = .6 / SIZE[0]
def minus(s): return s.replace("-", "\u2212")
def num(v, d=1): s = f"{v:.{d}f}"; return minus(s[1:] if s[0] == "-" and float(s) == 0 else s)
def entry(v, column):
    """A value of a 4 x 4 matrix: 0 and 1 short, positions with one digit, the rest with three."""
    return num(round(v), 0) if abs(v - round(v)) < 1e-6 and abs(v) < 1.5 else num(v, 1 if column == 3 else 3)

class Sheet:
    def __init__(s, f):
        s.f, s.items, s.known = f, [], {}; c = bpy.data.curves.new("ruler", "FONT"); c.font = s.font = bpy.data.fonts.get("Inter.woff2") or bpy.data.fonts.load(os.path.join(FONTS, "Inter.woff2")); s.ruler = bpy.data.objects.new("ruler", c); f.scene.collection.objects.link(s.ruler); s.ruler.hide_render = True; f.updates.append(s.update)
    def measure(s, text):
        if text not in s.known: s.ruler.data.body = text; bpy.context.view_layer.update(); s.known[text] = s.ruler.dimensions.x
        return s.known[text]
    def width(s, text, px): return (s.measure("|" + text + "|") - s.measure("||")) * px * 1.28      # the two lines keep the spaces at the ends
    def material(s, strength):
        m = bpy.data.materials.new("ink"); m.use_nodes = True; t = m.node_tree; t.nodes.clear(); e, o, x, r = (t.nodes.new("Shader" + "Node" + n) for n in ("Emission", "OutputMaterial", "MixShader", "BsdfTransparent")); e.inputs[1].default_value = strength
        t.links.new(r.outputs[0], x.inputs[1]); t.links.new(e.outputs[0], x.inputs[2]); t.links.new(x.outputs[0], o.inputs[0]); m.surface_render_method = "BLENDED"; return m, e.inputs[0], x.inputs[0]
    def keep(s, o, curve, colour, a, b, text=None, strength=1.5):
        m, c, x = s.material(strength); curve.materials.append(m); s.f.scene.collection.objects.link(o); o.parent = s.f.camera; o.visible_shadow = False; s.items.append((o, c, x, colour, a, b, text))
    def word(s, x, y, text, px, colour, a, b, bold=False):
        c = bpy.data.curves.new("ink", "FONT"); c.font = s.font; live = callable(text); c.body = "" if live else text; c.size = px * U * 1.28; c.offset = px * U * .012 if bold else 0
        o = bpy.data.objects.new("ink", c); o.location = ((x - SIZE[0] / 2) * U + s.f.shift * .6, (SIZE[1] / 2 - y) * U, -1.); s.keep(o, c, colour, a, b, text if live else None, 2.4 if bold else 1.5)
    def line(s, x, y, pieces, a, b, px=36, bold=False):
        """Returns where the line ends."""
        cut = [(q, *p[1:]) for p in pieces for q in (p[0].replace("ᵀ", "|ᵀ|").split("|") if isinstance(p[0], str) and "ᵀ" in p[0] else [p[0]]) if q != ""]      # the font has no raised T
        for p in cut:
            if p[0] == "ᵀ": s.word(x, y - px * .42, "T", px * .6, p[1], a, b, bold); x += s.width("T", px * .6) + px * .06; continue
            s.word(x, y, p[0], px, p[1], a, b, bold); x += s.width(p[2] if len(p) > 2 else p[0], px)
        return x
    def matrix(s, x, y, rows, colour, a, b, px=30, when=None):
        """when(row, column): the time at which a single value comes. rows: texts or functions of the time. colour: one colour, or colour(row, column). Every column ends at its right edge. y: the foot of the first row. Returns the right edge."""
        high = px * 1.62; n = len(rows); wide = [max(s.width(q if isinstance(q, str) else "\u22120.000" if j < 3 else "\u2212000.0", px) for q in (r[j] for r in rows)) for j in range(len(rows[0]))]; left = x + px * .5; at = left
        for j, w in enumerate(wide):
            for i in range(n):
                q = rows[i][j]; live = callable(q); s.word(at + (0 if live else w - s.width(q, px)), y + i * high, q, px, colour(i, j) if callable(colour) and colour.__code__.co_argcount == 2 else colour, when(i, j) if when else a, b)
            at += w + px * .75
        right = at - px * .75 + px * .5; top, foot = y - px * 1.12, y + (n - 1) * high + px * .42
        for e, d in ((x, 1), (right, -1)):
            c = bpy.data.curves.new("bracket", "CURVE"); c.dimensions = "3D"; c.bevel_depth = 1.3 * U; p = c.splines.new("POLY"); p.points.add(3)
            for q, (u, v) in zip(p.points, ((e + d * 9, top), (e, top), (e, foot), (e + d * 9, foot))): q.co = ((u - SIZE[0] / 2) * U + s.f.shift * .6, (SIZE[1] / 2 - v) * U, -1, 1)
            s.keep(bpy.data.objects.new("bracket", c), c, GREY, a, b)
        return right
    def update(s, t):
        for o, c, x, colour, a, b, text in s.items:
            k = ease((t - a) / .4) * ease((b - t) / .4); o.hide_render = k <= .001
            if o.hide_render: continue
            x.default_value = k; c.default_value = (*(colour(t) if callable(colour) else colour), 1)
            if text: o.data.body = text(t)

def curtain(f):
    """A dark sheet behind the words and in front of the scene. Returns a function: 0 open, 1 closed."""
    bpy.ops.mesh.primitive_plane_add(size=2); o = bpy.context.object; o.parent = f.camera; o.location = (0, 0, -1.03); o.visible_shadow = False; m = Sheet.material(None, 1.)
    m[1].default_value = (.012, .014, .018, 1); o.data.materials.append(m[0])
    def close(k): o.hide_render = k <= .001; m[2].default_value = k
    return close
