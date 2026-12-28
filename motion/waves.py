"""Sound that can be seen. The sound field is calculated on a sheet at the height of the sensor: a pulse spreads out, weaker to the sides (motion.sound.beam),
and a smooth wall sends it back as if it came from the mirror image of the sensor. The rings are drawn wider apart than real ultrasound, or they could not be seen."""
import numpy as np
from motion.sound import beam
ANGLES = np.linspace(-np.pi, np.pi, 2881); TABLE = np.where(np.abs(ANGLES) < np.pi / 2, beam(ANGLES), 0)      # the beam, calculated once
RING, RINGS = .085, 4      # distance between the rings, and how many a pulse has

def pulse(X, Y, source, direction, way):
    """Strength of a pulse on the points X, Y after it has gone this way. direction: where the sensor looks (radians)."""
    dx, dy = X - source[0], Y - source[1]; r = np.hypot(dx, dy); a = np.angle(np.exp(1j * (np.arctan2(dy, dx) - direction))); u = way - r; length = RING * RINGS
    shape = np.where((u > 0) & (u < length), np.sin(np.pi * np.clip(u / length, 0, 1)) * (.5 + .5 * np.cos(2 * np.pi * u / RING)), 0); return shape * np.interp(a, ANGLES, TABLE) / np.sqrt(np.maximum(r, .4) / .4)

class Wall:
    def __init__(s, x, y=0., tilt=0., half=1.2): s.c, s.n, s.half = np.array([x, y]), np.array([-np.cos(tilt), -np.sin(tilt)]), half      # n: from the wall towards the sensor
    def mirror(s, p): p = np.asarray(p, float); return p + 2 * ((s.c - p) @ s.n) * s.n
    def turned(s, d): v = np.array([np.cos(d), np.sin(d)]); v = v - 2 * (v @ s.n) * s.n; return np.arctan2(v[1], v[0])
    def side(s, X, Y): return (X - s.c[0]) * s.n[0] + (Y - s.c[1]) * s.n[1]
    def through(s, X, Y, p):
        """Does the straight line from p to the points cross the wall?"""
        a, b = s.side(*p), s.side(X, Y); k = np.where(a * b < 0, a / np.where(a - b == 0, 1, a - b), 0); hx, hy = p[0] + k * (X - p[0]), p[1] + k * (Y - p[1]); along = (hx - s.c[0]) * -s.n[1] + (hy - s.c[1]) * s.n[0]; return (a * b < 0) & (np.abs(along) < s.half)

def field(X, Y, sensor, direction, way, wall=None):
    """The pulse on its way out, and its echo from the wall."""
    out = pulse(X, Y, sensor, direction, way)
    if wall is None: return out, 0 * out
    m = wall.mirror(sensor); return np.where(wall.through(X, Y, sensor), 0, out), np.where((wall.side(X, Y) > 0) & wall.through(X, Y, m), pulse(X, Y, m, wall.turned(direction), way), 0)

class Sheet:
    """Shows the sound in the film: the pulse in blue, the echo in yellow."""
    def __init__(s, f, x0, x1, y0, y1, z, fine=220):
        import bpy
        s.nx, s.ny = int((x1 - x0) * fine), int((y1 - y0) * fine); s.X, s.Y = np.meshgrid(np.linspace(x0, x1, s.nx), np.linspace(y0, y1, s.ny)); e = np.minimum.reduce([s.X - x0, x1 - s.X, s.Y - y0, y1 - s.Y]) / .35; s.edge = np.clip(e, 0, 1)
        s.image = bpy.data.images.new("sound", s.nx, s.ny, alpha=True, float_buffer=True); s.image.colorspace_settings.name = "Non-Color"
        bpy.ops.mesh.primitive_plane_add(size=1, location=((x0 + x1) / 2, (y0 + y1) / 2, z)); o = bpy.context.object; o.scale = (x1 - x0, y1 - y0, 1); o.visible_shadow = False
        m = bpy.data.materials.new("sound"); m.use_nodes = True; t = m.node_tree; t.nodes.clear(); N = {k: t.nodes.new("ShaderNode" + n) for k, n in dict(uv="TexCoord", im="TexImage", em="Emission", tr="BsdfTransparent", mix="MixShader", out="OutputMaterial").items()}
        N["im"].image = s.image; N["im"].extension = "CLIP"; N["em"].inputs["Strength"].default_value = 1.6; L = t.links.new; L(N["uv"].outputs["UV"], N["im"].inputs["Vector"]); L(N["im"].outputs["Color"], N["em"].inputs["Color"]); L(N["im"].outputs["Alpha"], N["mix"].inputs[0]); L(N["tr"].outputs[0], N["mix"].inputs[1]); L(N["em"].outputs[0], N["mix"].inputs[2]); L(N["mix"].outputs[0], N["out"].inputs[0]); m.surface_render_method = "BLENDED"; o.data.materials.append(m)
    def show(s, pulses, strength=1.):
        """pulses: a list of (out, echo)."""
        a = sum(p[0] for p in pulses) if pulses else 0 * s.X; b = sum(p[1] for p in pulses) if pulses else 0 * s.X; a, b = (np.clip(q, 0, 1) ** .6 * s.edge * strength for q in (a, b)); A = np.clip(a + b, 0, 1); w = np.maximum(a + b, 1e-6)
        C = (a[..., None] * (.04, .62, .95) + b[..., None] * (1., .62, .05)) / w[..., None]; s.image.pixels.foreach_set(np.concatenate([C, A[..., None]], -1).astype(np.float32).ravel()); s.image.update()

BLUE, YELLOW, PINK, ORANGE = (.04, .62, .95), (1., .62, .05), (.95, .16, .62), (1., .25, .04)

def paint(sheet, layers):
    """Like Sheet.show, with a colour for each layer: a list of (field, colour)."""
    A = [(np.clip(a, 0, 1) ** .6 * sheet.edge, c) for a, c in layers]; total = sum((a for a, _ in A), 0 * sheet.X); C = sum((a[..., None] * np.array(c) for a, c in A), np.zeros((*sheet.X.shape, 3))) / np.maximum(total, 1e-6)[..., None]
    sheet.image.pixels.foreach_set(np.concatenate([C, np.clip(total, 0, 1)[..., None]], -1).astype(np.float32).ravel()); sheet.image.update()

def echo_way(source, wall, receiver):
    """How far the sound goes from the source over the wall to the receiver, or None if the mirror point is not on the wall."""
    m = wall.mirror(source); q = np.asarray(receiver, float); return float(np.hypot(*(q - m))) if wall.through(q[0], q[1], m) else None

def line(f, symbol, text, state, column=250):
    """A line with a live value. state(t): 0 waiting, 1 right (blue), 2 wrong (orange)."""
    y = f.row; f.row += 66; (_, ca), (b, cb) = f.word(96, y, symbol, 44, (.5, .5, .5), True), f.word(column, y, "", 44, (1, 1, 1)); grey = tuple(q * (.6 if f.look == "dark" else 2.5) for q in f.L["words"][:3]); right = (.10, .68, .88) if f.look == "dark" else tuple(f.L["accent"][:3])
    def update(t):
        b.data.body = text(t)
        for q in (ca, cb): q[0].default_value = (*(grey, right, (1., .22, .04))[state(t)], 1)
    f.updates.append(update)

class Shells:
    """The same sound in space: each ring is a thin shell, part of a sphere. high: half the height of the wall."""
    def __init__(s, f, colour, z, high, rings=RINGS, n=72, around=144):
        import bpy
        s.z, s.high, s.rings, s.t = z, high, rings, np.linspace(0, np.pi / 2, n); T, P = np.meshgrid(s.t, np.linspace(0, 2 * np.pi, around, endpoint=False), indexing="ij"); s.d = np.stack([np.cos(T), np.sin(T) * np.cos(P), np.sin(T) * np.sin(P)], -1).reshape(-1, 3); s.b = np.interp(T.ravel(), ANGLES, TABLE); k = n * around
        F = [(q * k + i * around + j, q * k + i * around + (j + 1) % around, q * k + (i + 1) * around + (j + 1) % around, q * k + (i + 1) * around + j) for q in range(rings) for i in range(n - 1) for j in range(around)]
        s.m = bpy.data.meshes.new("shells"); s.m.from_pydata([(0, 0, 0)] * (k * rings), [], F); s.a = s.m.attributes.new("strength", "FLOAT", "POINT"); s.m.polygons.foreach_set("use_smooth", [True] * len(F)); s.o = bpy.data.objects.new("shells", s.m); f.scene.collection.objects.link(s.o); s.o.visible_shadow = False
        m = bpy.data.materials.new("shells"); m.use_nodes = True; t = m.node_tree; t.nodes.clear(); N = {q: t.nodes.new("ShaderNode" + w) for q, w in dict(at="Attribute", lw="LayerWeight", mr="MapRange", mul="Math", em="Emission", tr="BsdfTransparent", mix="MixShader", out="OutputMaterial").items()}; L = t.links.new
        N["at"].attribute_name = "strength"; N["lw"].inputs["Blend"].default_value = .35; N["mr"].inputs["To Min"].default_value = .10; N["mr"].inputs["To Max"].default_value = .75; N["mul"].operation = "MULTIPLY"; N["em"].inputs["Color"].default_value = (*colour, 1); N["em"].inputs["Strength"].default_value = 1.6
        L(N["lw"].outputs["Facing"], N["mr"].inputs["Value"]); L(N["mr"].outputs["Result"], N["mul"].inputs[0]); L(N["at"].outputs["Fac"], N["mul"].inputs[1]); L(N["mul"].outputs[0], N["mix"].inputs[0]); L(N["tr"].outputs[0], N["mix"].inputs[1]); L(N["em"].outputs[0], N["mix"].inputs[2]); L(N["mix"].outputs[0], N["out"].inputs[0]); m.surface_render_method = "BLENDED"; s.m.materials.append(m)
    def show(s, source, direction, way, wall=None, echo=False, strength=1.):
        """source: the sensor. echo: the shells that the wall sends back instead of those going out."""
        p = np.asarray(source, float); c, q = np.cos(direction), np.sin(direction)
        if echo: p = wall.mirror(p); v = wall.turned(direction); c, q = np.cos(v), np.sin(v)
        D = np.stack([s.d[:, 0] * c - s.d[:, 1] * q, s.d[:, 0] * q + s.d[:, 1] * c, s.d[:, 2]], -1); V, A = [], []; soft = lambda x: np.clip(x / .05, 0, 1)
        for k in range(s.rings):
            r = way - (k + .5) * RING; W = np.array([*p, s.z]) + max(r, 0) * D; a = s.b * np.sin(np.pi * (k + .5) / s.rings) / np.sqrt(max(r, .4) / .4) * (r > .02) * soft(W[:, 2])      # nothing below the floor
            if wall is not None:
                h, g = wall.side(*p), wall.side(W[:, 0], W[:, 1]); u = np.where(h * g < 0, h / np.where(h == g, 1, h - g), 0); H = np.array([*p, s.z]) + u[:, None] * (W - np.array([*p, s.z])); along = np.abs((H[:, 0] - wall.c[0]) * -wall.n[1] + (H[:, 1] - wall.c[1]) * wall.n[0]); hit = (h * g < 0) * soft(wall.half - along) * soft(2 * s.high - H[:, 2]) * soft(H[:, 2]); a = a * (hit if echo else 1 - hit)
            V.append(W); A.append(a * strength)
        s.m.vertices.foreach_set("co", np.concatenate(V).astype(np.float32).ravel()); s.a.data.foreach_set("value", np.concatenate(A).astype(np.float32)); s.m.update(); s.o.hide_render = float(np.max(A)) < .004

def live(f, symbol, text, active):
    """A line with a live value, like Film.value, but text(t) returns the finished words."""
    from mathutils import Vector
    y = f.row; f.row += 66; (_, ca), (b, cb) = f.word(96, y, symbol, 44, (.5, .5, .5), True), f.word(182, y, "", 44, (1, 1, 1)); on, off = Vector((.10, .68, .88)) if f.look == "dark" else Vector(f.L["accent"]), Vector(f.L["words"]) * (.6 if f.look == "dark" else 2.5)
    def update(t):
        b.data.body = text(t); c = off.lerp(on, active(t))
        for q in (ca, cb): q[0].default_value = (*c, 1)
    f.updates.append(update)

def sensor(f, at, direction=0.):
    """An ultrasonic sensor with sender and receiver, larger than in reality."""
    from math import cos, sin
    from mathutils import Matrix
    parts = [f.done(f.box((.09, 1.02, .5), (-.12, 0, 0)), f.STILL, .02)]
    for y in (-.26, .26): parts += [f.done(f.cut(f.cylinder(.19, .24, (0, y, 0), "x"), f.cylinder(.15, .1, (.12, y, 0), "x")), f.PIN, .01), f.done(f.cylinder(.15, .02, (.06, y, 0), "x"), f.LINE, 0)]
    parts.append(f.done(f.box((.3, .7, .06), (-.12, 0, -at[2] + .03)), f.STILL, .015)); parts.append(f.done(f.box((.07, .14, at[2]), (-.12, 0, -at[2] / 2)), f.STILL, .01)); g = f.group(*parts); g.matrix_world = Matrix.Translation(at) @ Matrix.Rotation(direction, 4, "Z"); return g
