"""The look that all films of Robotics in Motion share: materials, light, floor, camera, words, arrows and simple parts.

A film is a Python file with a function build(film). It makes the parts, says how long one round takes, and returns a function pose(t)
that puts everything where it belongs at the time t. The last picture goes over into the first, so every film can run in a loop.

Colours: what moves is orange (what it drives is yellow), what stands still is steel, what explains is blue.
"""
import os
from math import cos, pi, radians, sin, tau

import bpy
from mathutils import Matrix, Vector

SIZE = 1920, 1080
LOOKS = {
    "dark": dict(still=((.34, .37, .42), .8, .38), moves=((.90, .20, .02), .2, .32), pin=((.75, .76, .78), 1., .2), floor=((.035, .038, .045), 0, .45), line=((.02, .02, .025), 0, .6), accent=(.04, .62, .85), title=(1, 1, 1), words=(.55, .60, .66), dim=.10, bright=1.5, light=1.),
    "light": dict(still=((.42, .46, .52), .85, .38), moves=((.90, .20, .02), .2, .32), pin=((.75, .76, .78), 1., .2), floor=((.80, .81, .83), 0, .6), line=((.55, .57, .6), 0, .6), accent=(.0, .16, .45), title=(.01, .015, .03), words=(.06, .08, .11), dim=.0, bright=.5, light=.8),
}
FONTS = os.path.join(bpy.utils.resource_path("LOCAL"), "datafiles", "fonts")


# ---- Time

def swing(t, start, end):
    """From 0 to 1 and back to 0 between start and end, gently."""
    return (1 - cos(tau * (t - start) / (end - start))) / 2 if start < t < end else 0.

def sway(t, start, end):
    """From 0 to one side, to the other side and back, between start and end, gently: -1 to 1."""
    u = tau * (t - start) / (end - start); return sin(u) * (1 - cos(u)) / 1.299 if start < t < end else 0.

def shown(t, start, end, soft=.35):
    """1 between start and end, 0 elsewhere, with a soft change."""
    s = lambda x: min(1., max(0., x)); s2 = lambda x: s(x) ** 2 * (3 - 2 * s(x)); return s2((t - start) / soft) * s2((end - t) / soft)


class Film:
    def __init__(self, look="dark"):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        self.look, self.L, self.scene = look, LOOKS[look], bpy.context.scene
        self.STILL, self.MOVES, self.PIN, self.FLOOR, self.LINE = (self.material(n, *self.L[n]) for n in ("still", "moves", "pin", "floor", "line"))
        self.DRIVEN = self.material("driven", (.93, .50, .04), .2, .32)
        self.seconds, self.centre, self.wide, self.updates = 8., (0, 0, 1.2), 1.1, []

    # ---- Materials
    def material(self, name, colour, metal=0., rough=.4, glow=0.):
        m = bpy.data.materials.new(name); m.use_nodes = True; s = m.node_tree.nodes["Principled BSDF"]
        s.inputs["Base Color"].default_value = (*colour, 1); s.inputs["Metallic"].default_value = metal; s.inputs["Roughness"].default_value = rough
        s.inputs["Emission Color"].default_value = (*colour, 1); s.inputs["Emission Strength"].default_value = glow; return m

    def flat(self, colour, strength=1.):
        """Only its own light: for words."""
        m = bpy.data.materials.new("flat"); m.use_nodes = True; t = m.node_tree; t.nodes.clear(); e = t.nodes.new("ShaderNodeEmission"); o = t.nodes.new("ShaderNodeOutputMaterial")
        e.inputs[0].default_value = (*colour, 1); e.inputs[1].default_value = strength; t.links.new(e.outputs[0], o.inputs[0]); return m

    # ---- Parts
    def done(self, o, m, bevel=.018):
        o.data.materials.clear(); o.data.materials.append(m)
        if bevel: b = o.modifiers.new("edges", "BEVEL"); b.width, b.segments, b.limit_method, b.angle_limit = bevel, 3, "ANGLE", radians(40)
        bpy.context.view_layer.objects.active = o; o.select_set(True); bpy.ops.object.shade_smooth_by_angle(angle=radians(35)); o.select_set(False); return o

    def box(self, size, at=(0, 0, 0)):
        bpy.ops.mesh.primitive_cube_add(size=1, location=at); o = bpy.context.object; o.scale = size; bpy.ops.object.transform_apply(location=False, rotation=False); return o

    def cylinder(self, r, h, at=(0, 0, 0), axis="z", corners=96):
        bpy.ops.mesh.primitive_cylinder_add(radius=r, depth=h, location=at, vertices=corners, rotation={"z": (0, 0, 0), "x": (0, pi / 2, 0), "y": (pi / 2, 0, 0)}[axis]); bpy.ops.object.transform_apply(location=False, scale=False); return bpy.context.object

    def ball(self, r, at=(0, 0, 0)): bpy.ops.mesh.primitive_uv_sphere_add(radius=r, location=at, segments=96, ring_count=48); return bpy.context.object

    def _bool(self, o, others, how):
        for c in others:
            b = o.modifiers.new("cut", "BOOLEAN"); b.object, b.operation, b.solver = c, how, "EXACT"; bpy.context.view_layer.objects.active = o; bpy.ops.object.modifier_apply(modifier=b.name); bpy.data.objects.remove(c)
        return o
    def cut(self, o, *others): return self._bool(o, others, "DIFFERENCE")
    def join(self, o, *others): return self._bool(o, others, "UNION")

    def group(self, *objects):
        """One handle for several parts: set its matrix_world to move them together. They are built where they belong when it is at the origin."""
        g = bpy.data.objects.new("group", None); self.scene.collection.objects.link(g)
        for o in objects: o.parent = g
        return g

    # ---- Arrows
    def arrow(self, points, both=True, r=.028):
        """An arrow along the points. Returns its objects and a function glow(0 to 1)."""
        P = [Vector(p) for p in points]; m = self.material("arrow", self.L["accent"], 0, .4); c = bpy.data.curves.new("arrow", "CURVE"); c.dimensions = "3D"; c.bevel_depth = r; c.bevel_resolution = 6
        s = c.splines.new("POLY"); s.points.add(len(P) - 1); [setattr(p, "co", (*q, 1)) for p, q in zip(s.points, P)]
        o = bpy.data.objects.new("arrow", c); self.scene.collection.objects.link(o); c.materials.append(m); parts = [o]
        for at, way in [(P[-1], P[-1] - P[-2])] + ([(P[0], P[0] - P[1])] if both else []):
            bpy.ops.mesh.primitive_cone_add(radius1=r * 3, depth=r * 7, vertices=48, location=at + way.normalized() * r * 2.5); h = bpy.context.object; h.rotation_euler = way.to_track_quat("Z", "Y").to_euler(); parts.append(self.done(h, m, 0))
        n = m.node_tree.nodes["Principled BSDF"].inputs; full, grey = Vector(self.L["accent"]), Vector(self.L["words"]) * .55
        def glow(x): n["Base Color"].default_value = (*grey.lerp(full, x), 1); n["Emission Strength"].default_value = self.L["dim"] + (self.L["bright"] - self.L["dim"]) * x
        glow(1); return parts, glow
    def straight(self, a, b, **k): return self.arrow([Vector(a), Vector(a).lerp(Vector(b), .5), Vector(b)], **k)
    def arc(self, centre, u, v, r, a0, a1, **k): c, u, v = Vector(centre), Vector(u).normalized(), Vector(v).normalized(); return self.arrow([c + r * (cos(t) * u + sin(t) * v) for t in (radians(a0 + (a1 - a0) * i / 60) for i in range(61))], **k)

    # ---- Words. Places are in pixels of a picture of 1920 x 1080, from the upper left corner, at the foot of the line
    def word(self, x, y, text, px, colour, bold=False):
        f = os.path.join(FONTS, "Inter.woff2"); font = bpy.data.fonts.get("Inter.woff2") or bpy.data.fonts.load(f); c = bpy.data.curves.new("word", "FONT"); c.font = font; c.body = text; u = .6 / SIZE[0]; c.size = px * u * 1.28
        if bold: c.offset = px * u * .014
        o = bpy.data.objects.new("word", c); self.scene.collection.objects.link(o); o.parent = self.camera; o.location = ((x - SIZE[0] / 2) * u + self.shift * .6, (SIZE[1] / 2 - y) * u, -1.); m = self.flat(colour, 3.2 if bold and min(colour) > .9 else 1.5 if self.look == "dark" else 1.); c.materials.append(m); o.visible_shadow = False;
        return o, m.node_tree.nodes["Emission"].inputs
    def heading(self, title, freedom, explained):
        y = 400
        for l in title.split("|"):
            if "G" in l:      # Blender draws a spike at a bold G, so the thin word is drawn eight times, each a little shifted
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        if dx or dy: o, _ = self.word(92 + 1.65 * dx, y + 1.65 * dy, l, 118, self.L["title"], True); o.data.offset = 0
            else: self.word(92, y, l, 118, self.L["title"], True)
            y += 128
        self.word(96, y - 28, freedom, 42, self.L["accent"] if self.look == "light" else (.10, .68, .88), True); y += 28
        for l in explained.split("|"): self.word(96, y, l, 33, self.L["words"]); y += 48
        self.row = y + 48
    def value(self, symbol, unit, read, active):
        """A line such as  θ  35°  that lives: read(t) gives the number, active(t) how strongly it lights up (0 to 1)."""
        y = self.row; self.row += 66; (a, ca), (b, cb) = self.word(96, y, symbol, 44, (.5, .5, .5), True), self.word(182, y, "", 44, (1, 1, 1)); on, off = Vector((.10, .68, .88)) if self.look == "dark" else Vector(self.L["accent"]), Vector(self.L["words"]) * (.6 if self.look == "dark" else 2.5)
        def update(t):
            v = read(t); b.data.body = (f"{v:.0f}" if abs(v) >= .5 else "0").replace("-", "\u2212") + unit; c = off.lerp(on, active(t))
            for q in (ca, cb): q[0].default_value = (*c, 1)
        self.updates.append(update)

    # ---- Stage
    def stage(self, centre, wide=1.1, high=24, side=-58, shift=-.16, floor=200):
        """Floor, light, sky and camera. centre: what the camera looks at; wide: 1 for something about 3 units high."""
        sc, L = self.scene, self.L; self.shift = shift; bpy.ops.mesh.primitive_plane_add(size=floor); bpy.context.object.visible_shadow = False; bpy.context.object.data.materials.append(self.FLOOR); c = Vector(centre)
        cam = bpy.data.cameras.new("camera"); cam.lens, cam.sensor_width, cam.shift_x, cam.clip_start = 60, 36, shift, .05; self.camera = co = bpy.data.objects.new("camera", cam); sc.collection.objects.link(co); sc.camera = co
        g, h = radians(side), radians(high); co.location = c + Vector((cos(g) * cos(h), sin(g) * cos(h), sin(h))) * 10.2 * wide; co.rotation_euler = (c - co.location).to_track_quat("-Z", "Y").to_euler()
        for at, power, size, colour in (((3.5, -4.5, 6.5), 900, 1.6, (1, .95, .88)), ((-.5, -7, 2.5), 320, 4, (.9, .95, 1)), ((-5, -2.5, 4), 260, 4, (.65, .8, 1)), ((-2, 5, 4.5), 600, 2, (1, .86, .7))):
            d = bpy.data.lights.new("light", "AREA"); d.energy, d.size, d.color = power * L["light"], size, colour; l = bpy.data.objects.new("light", d); l.location = at; l.rotation_euler = (c - Vector(at)).to_track_quat("-Z", "Y").to_euler(); sc.collection.objects.link(l)
        W = bpy.data.worlds.new("sky"); sc.world = W; W.use_nodes = True; t = W.node_tree; b = t.nodes["Background"]; tc, sx, cr = (t.nodes.new("ShaderNode" + n) for n in ("TexCoord", "SeparateXYZ", "ValToRGB"))
        t.links.new(tc.outputs["Generated"], sx.inputs[0]); t.links.new(sx.outputs["Z"], cr.inputs[0]); t.links.new(cr.outputs[0], b.inputs[0]); e = cr.color_ramp.elements
        sky = [(0, (.02, .025, .035)), (.35, (.05, .06, .08)), (.62, (.62, .6, .56)), (.8, (.12, .14, .17)), (1, (.30, .33, .38))] if self.look == "dark" else [(0, (.6, .62, .65)), (.45, (.35, .37, .4)), (.6, (1, 1, 1)), (1, (.9, .92, .95))]
        e[0].position, e[0].color = sky[0][0], (*sky[0][1], 1); e[1].position, e[1].color = sky[-1][0], (*sky[-1][1], 1)
        for p, q in sky[1:-1]: e.new(p).color = (*q, 1)
        b.inputs[1].default_value = 1. if self.look == "dark" else .75

    def camera_ready(self, samples, size):
        R = self.scene.render; R.engine = "BLENDER_EEVEE"; self.scene.eevee.taa_render_samples = samples; self.scene.eevee.use_raytracing = True; self.scene.eevee.shadow_pool_size = "1024"; R.resolution_x, R.resolution_y = size; self.scene.view_settings.view_transform = "AgX"; self.scene.view_settings.look = "AgX - Medium High Contrast"; R.image_settings.file_format = "PNG"
