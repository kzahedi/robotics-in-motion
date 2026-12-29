"""Force sensor with a strain gauge: a bar bends under a force, a thin wire on it gets longer, and its resistance grows. Heat does the same, so one wire alone can be fooled; a second one below the bar helps.
Example: 350 ohm, gauge factor 2, 25 millionths of strain for each newton, 10 millionths for each degree of heat. The bending is drawn much larger."""
from math import pi, sin
import numpy as np
from mathutils import Matrix, Vector
from motion.light import BLUE, YELLOW, ease, glow, Wire
from motion.panel import number, row

R0, K, PER_N, PER_DEG = 350., 2., 25e-6, 10e-6; LOAD, HEAT = 20., 30.; LONG, W, H = 2.7, .62, .13; X0, Z0 = -1.2, 1.15
bump = lambda t, a, b, s=.8: ease((t - a) / s) * (1 - ease((t - b) / s))
def force(t): return LOAD * (bump(t, 1.2, 4.6) + bump(t, 15.2, 18.2)); 
def heat(t): return HEAT * bump(t, 7.4, 19.4, 1.4)
def ohms(t, side=1): return R0 * (1 + K * (side * PER_N * force(t) + PER_DEG * heat(t)))
def one(t): return (ohms(t) - R0) / R0 / K / PER_N      # what the upper wire alone says
def both(t): return (ohms(t) - ohms(t, -1)) / 2 / R0 / K / PER_N
def bar(t): d = .5 * force(t) / LOAD; return lambda x: -d * (x / LONG) ** 2 * (3 - x / LONG) / 2      # the line of a bar that is held at one end
def build(f):
    import bpy
    f.seconds = 21.; n = 40; G = np.linspace(0, LONG, n); steel = f.material("bar", (.34, .37, .42), .8, .38); s = steel.node_tree.nodes["Principled BSDF"].inputs
    f.done(f.box((.42, 1.1, 1.75), (X0 - .19, 0, .875)), f.STILL, .03); f.done(f.box((1.1, 1.5, .08), (X0 - .1, 0, .04)), f.STILL, .02)
    m = bpy.data.meshes.new("bar"); m.from_pydata([(0, 0, 0)] * (4 * n), [], [(4 * i + a, 4 * i + 4 + a, 4 * i + 4 + (a + 1) % 4, 4 * i + (a + 1) % 4) for i in range(n - 1) for a in range(4)] + [(0, 1, 2, 3), tuple(4 * n - 1 - a for a in range(4))]); m.materials.append(steel); o = bpy.data.objects.new("bar", m); f.scene.collection.objects.link(o)
    weight = f.group(f.done(f.cylinder(.25, .34, (0, 0, .17)), f.MOVES, .02), f.done(f.cylinder(.07, .1, (0, 0, .38)), f.MOVES, .012), f.done(f.cylinder(.13, .05, (0, 0, .45)), f.MOVES, .012))
    loops = 5; U, V = [], []      # the wire goes back and forth along the bar
    for i in range(loops): e = (.35, 1.25) if i % 2 == 0 else (1.25, .35); U += list(np.linspace(*e, 12)); V += [(-.21 + .42 * i / (loops - 1))] * 12
    U, V = np.array([.12, .35 - .001] + U + [1.25, .12]), np.array([V[0], V[0]] + V + [V[-1], V[-1]]); U[-2] = 1.25; U = U[:-1]; V = V[:-1]; up, down = Wire(f, len(U), glow(f, BLUE, 1.8)[0], .011), Wire(f, len(U) + n, glow(f, YELLOW, 1.8)[0], .013); foil = f.material("foil", (.05, .09, .13), .0, .5)
    f.stage((0, 0, .85), 1.12, high=22, side=-66); f.heading("Force|sensor", "a longer wire has more resistance", "a force bends the bar,|and stretches the wire on it")
    part = lambda t: 0 if t < 13. else 1; wrong = lambda t: abs(one(t) - force(t)) > 1.
    row(f, ("load", "load"), (lambda t: number(force(t), " N"),) * 2, lambda t: 1, part, 330); row(f, ("heat", "upper wire"), (lambda t: "+" + number(heat(t), " °C"), lambda t: f"{ohms(t):.2f} Ω"), lambda t: 1 if part(t) or heat(t) > .5 else 0, part, 330)
    row(f, ("wire", "lower wire"), (lambda t: f"{ohms(t):.2f} Ω", lambda t: f"{ohms(t, -1):.2f} Ω"), lambda t: 1, part, 330); row(f, ("measured", "measured"), (lambda t: number(one(t), " N"), lambda t: number(both(t), " N")), lambda t: 2 if not part(t) and wrong(t) else 1, part, 330)
    def pose(t):
        z = bar(t); h = 1e-3; slope = lambda x: (z(x + h) - z(x)) / h; on = lambda x, y, q: (X0 + x - q * slope(x), y, Z0 + z(x) + q)
        m.vertices.foreach_set("co", np.array([on(x, y, q) for x in G for y, q in ((-W / 2, -H / 2), (W / 2, -H / 2), (W / 2, H / 2), (-W / 2, H / 2))], np.float32).ravel()); m.update()
        up.put([on(u, v, H / 2 + .012) for u, v in zip(U, V)]); down.put([on(x, -W / 2 - .012, -H / 2) for x in np.linspace(1.25, .12, n)] + [on(u, v, -H / 2 - .012) for u, v in zip(U, V)]); down.o.hide_render = t < 13. or t > 20.3
        lift = 2.4 * (1 - bump(t, .3, 5.4, .9) - bump(t, 14.3, 19., .9)); x = LONG - .32; weight.matrix_world = Matrix.Translation(on(x, 0, H / 2)) @ Matrix.Rotation(-np.arctan(slope(x)), 4, "Y") if lift < .001 else Matrix.Translation(Vector(on(x, 0, H / 2)) + Vector((0, 0, lift)))
        for q in weight.children: q.hide_render = lift > 2.399
        k = heat(t) / HEAT; s["Emission Color"].default_value = (1., .10, .01, 1); s["Emission Strength"].default_value = .55 * k
    return pose
