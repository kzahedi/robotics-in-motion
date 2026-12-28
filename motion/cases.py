"""For films that show the same machine several times, each time with another part held still. Orange drives, yellow is driven, steel is held."""
from math import cos, pi, sin, tau
import bpy
from mathutils import Matrix, Vector
WAIT, RAMP = .9, .8      # seconds: before the movement starts, and to get up to speed

class Cases:
    def __init__(self, f, runs):
        """runs: for each case (length of the case, seconds at full speed)."""
        self.f, self.runs = f, runs; self.start = [sum(r[0] for r in runs[:i]) for i in range(len(runs))]; f.seconds = sum(r[0] for r in runs); self.parts = []; self.sets = [[] for _ in runs]
    def now(self, t):
        """Which case, and the seconds since it began."""
        t %= self.f.seconds; i = max(k for k, s in enumerate(self.start) if t >= s - 1e-9); return i, t - self.start[i]
    def done(self, t):
        """How much of each case's movement is over (0 to 1)."""
        i, u = self.now(t); v = self.runs[i][1]; u = min(max(u - WAIT, 0.), v + RAMP); ramp = lambda x: x / 2 - RAMP / tau * sin(pi * x / RAMP)      # way during the first x seconds
        way = ramp(u) if u < RAMP else u - RAMP / 2 if u < v else v - ramp(v + RAMP - u); return [1. if k < i else way / v if k == i else 0. for k in range(len(self.runs))]
    def part(self, name, roles):
        """A material that changes with the role of its part in each case: drives, driven or held."""
        m = self.f.material(name, (1, 1, 1)); L = self.f.L; look = {"drives": L["moves"], "driven": ((.93, .50, .04), .2, .32), "held": L["still"]}; self.parts.append((m, [look[r] for r in roles])); return m
    def only(self, i, objects): self.sets[i] += objects
    def words(self, title, cases):
        """cases: for each (ratio, explanation, [(name, speed)])."""
        f = self.f; y = 400
        for l in title.split("|"): f.word(92, y, l, 118, f.L["title"], True); y += 128
        blue = f.L["accent"] if f.look == "light" else (.10, .68, .88)
        for i, (ratio, text, rows) in enumerate(cases):
            q = y; self.only(i, [f.word(96, q - 28, ratio, 42, blue, True)[0]]); q += 28
            for l in text.split("|"): self.only(i, [f.word(96, q, l, 33, f.L["words"])[0]]); q += 48
            q += 44
            for name, speed in rows: held = speed == "held"; c = f.L["words"] if held else blue; self.only(i, [f.word(96, q, name, 36, c, True)[0], f.word(300, q, speed, 36, c)[0]]); q += 56
        f.updates.append(self.update)
    def update(self, t):
        i, u = self.now(t); x = min(1., u / .7); x = x * x * (3 - 2 * x)
        for m, looks in self.parts:
            (c0, m0, r0), (c1, m1, r1) = looks[i - 1], looks[i]; s = m.node_tree.nodes["Principled BSDF"].inputs; s["Base Color"].default_value = (*Vector(c0).lerp(Vector(c1), x), 1); s["Metallic"].default_value = m0 + (m1 - m0) * x; s["Roughness"].default_value = r0 + (r1 - r0) * x
        for k, objects in enumerate(self.sets):
            for o in objects: o.hide_render = k != i

def cradle(f, H, outer):
    """A base with two rollers that carry a ring, so that it can turn. Returns turn(angle of the ring)."""
    r = .16; d = outer + r; f.done(f.box((3.0, 1.0, .16), (0, .05, .08)), f.STILL, .03); R = []
    for s in (-1, 1):
        x, z = s * d * sin(.49), H - d * cos(.49); R.append((f.group(f.done(f.cylinder(r, .44, (0, 0, 0), "y"), f.PIN), f.done(f.cylinder(.06, .72, (0, 0, 0), "y"), f.PIN)), Vector((x, 0, z))))
        for y in (-.29, .29): f.done(f.box((.3, .08, z + .02), (x, y, (z + .02) / 2 + .08)), f.STILL, .015)
    def turn(a):
        for g, at in R: g.matrix_world = Matrix.Translation(at) @ Matrix.Rotation(a * outer / r, 4, "Y")
    return turn
