"""DC motor: a current in a magnetic field feels a force. A ring with two halves turns the current around every half turn, so the push always goes the same way. More load: slower, and more current. Held: most current, all of it becomes heat.
Example: 12 V, 1.2 ohms, 0.05 Nm per ampere, 0.3 A without load. One loop of wire is drawn; real motors have many."""
from math import cos, pi, radians, sin, tau
import numpy as np
from mathutils import Matrix, Vector
from motion.light import YELLOW, Dots, ease, glow
from motion.panel import label, number, row

V, OHM, K, FREE, HEAVY = 12., 1.2, .05, .3, 2.3; STALL = V / OHM; END = 19.6; H, R, X0, X1 = 1.42, .52, -.62, .62; SHOWN = .62      # turns per second in the film without load
T = np.linspace(0, END, 9801); DT = T[1] - T[0]
def current(t, a): return FREE + (HEAVY - FREE) * (ease((t - a) / .7) - ease((t - 16.6) / .9)) + (STALL - HEAVY) * (ease((t - a - 3.9) / .9) - ease((t - 15.9) / .9))
def speed(i): return (V - i * OHM) / K * 60 / tau      # turns per minute
def run(a):
    n = speed(np.array([current(t, a) for t in T])); w = n / speed(FREE) * SHOWN; q = np.concatenate([[0], np.cumsum((w[1:] + w[:-1]) / 2 * DT)]); q *= round(q[-1]) / q[-1]; return q, n
START = min(np.arange(6.8, 8.3, .02), key=lambda a: abs((run(a)[0][round(14.5 / DT)] - .28 + .25) % .5 - .25))      # the moment of the load, chosen so that the loop is held almost upright
TURNS, RPM = run(START); AMP = np.array([current(t, START) for t in T]); SIGN = np.where(np.sin(tau * TURNS + radians(20)) >= 0, 1., -1.)
FLOW = np.concatenate([[0], np.cumsum(SIGN[1:] * (.25 + .11 * AMP[1:]) * DT)])
at = lambda A, t: float(np.interp(t, T, A))

def build(f):
    f.seconds = END; W = Matrix.Translation((0, 0, H)); copper = f.material("copper", (.95, .30, .08), .7, .3); hot = copper.node_tree.nodes["Principled BSDF"].inputs; dark = f.material("carbon", (.02, .02, .025), 0, .5)
    f.done(f.box((4.3, 1.5, .14), (.12, 0, .07)), f.STILL, .03)
    for x in (-1.72, 1.12): f.done(f.join(f.box((.14, .36, H), (x, 0, H / 2)), f.cylinder(.18, .14, (x, 0, H), "x")), f.STILL, .02)
    north, south = f.material("north", (.62, .07, .10), .1, .4), f.material("south", (.10, .16, .30), .1, .4)      # the two poles
    for s, m, z in ((1, north, "N"), (-1, south, "S")):
        o = f.cut(f.box((1.25, .95, .46), (0, 0, H + s * .80)), f.cylinder(R + .13, 1.6, (0, 0, H), "x")); f.done(o, m, .02); w = label(f, z, (0, -.482, H + s * .87), .26, f.flat((1, 1, 1), 1.3)); w.rotation_euler = (pi / 2, 0, 0)
    f.done(f.box((1.25, .16, 2.06), (0, .56, H)), f.STILL, .02); f.done(f.box((1.0, .3, .30), (0, .45, .27)), f.STILL, .02)
    # What turns, built around the x-axis: the loop lies in the plane y = 0 and side 1 is on top when the angle is 90 degrees
    P = [Vector(p) for p in ((-1.32, .13, 0), (-.95, .13, 0), (X0 - .1, R, 0), (X1, R, 0), (X1, -R, 0), (X0 - .1, -R, 0), (-.95, -.13, 0), (-1.32, -.13, 0))]
    import bpy
    c = bpy.data.curves.new("loop", "CURVE"); c.dimensions = "3D"; c.bevel_depth = .048; c.bevel_resolution = 6; s = c.splines.new("POLY"); s.points.add(len(P) - 1); [setattr(p, "co", (*q, 1)) for p, q in zip(s.points, P)]; c.materials.append(copper); loop = bpy.data.objects.new("loop", c); f.scene.collection.objects.link(loop)
    half = lambda s: f.done(f.cut(f.cylinder(.2, .34, (-1.3, 0, 0), "x"), f.cylinder(.13, .5, (-1.3, 0, 0), "x"), f.box((.6, .5, .5), (-1.3, -s * (.25 - .018), 0))), copper, .006)
    shaft = f.done(f.cylinder(.055, 4.05, (.12, 0, 0), "x"), f.PIN, .008); core = f.done(f.cylinder(.125, .36, (-1.3, 0, 0), "x"), dark, .004)
    wheel = f.done(f.cut(f.cylinder(.62, .2, (1.72, 0, 0), "x"), *[f.cylinder(.13, .5, (1.72, .36 * cos(k * tau / 5), .36 * sin(k * tau / 5)), "x") for k in range(5)]), f.DRIVEN, .015)
    turn = f.group(loop, half(1), half(-1), shaft, core, wheel)
    for s in (1, -1): f.done(f.box((.2, .12, .2), (-1.3, 0, H + s * .305)), dark, .01); f.done(f.box((.24, .5, .05), (-1.3, .2, H + s * .43)), f.STILL, .01)
    f.done(f.box((.24, .08, 1.45), (-1.3, .46, H - .27)), f.STILL, .01)
    shoe = f.done(f.cut(f.box((.26, .42, .5), (1.72, -.78, H)), f.cylinder(.625, .6, (1.72, 0, H), "x")), f.PIN, .015); arm = f.done(f.box((.18, .5, .16), (1.72, -1.2, H)), f.PIN, .015); brake = f.group(shoe, arm)
    dots = Dots(f, 15, glow(f, YELLOW, 3.)[0], .05, 2); L = np.cumsum([0] + [(b - a).length for a, b in zip(P, P[1:])]); XYZ = np.array([p[:] for p in P])
    (top, gt), (low, gl) = f.straight((0, 0, 0), (0, 1, 0), both=False, r=.045), f.straight((0, 0, 0), (0, 1, 0), both=False, r=.045); push = [f.group(*top), f.group(*low)]
    f.stage((.12, 0, 1.22), 1.36, high=20, side=-52, floor=3000); f.heading("DC|motor", "force = current x field", "the commutator reverses the current|every half turn")
    load = lambda t: "stalled" if at(RPM, t) < 40 else "wheel braked" if at(AMP, t) > 1.2 else "none"; bad = lambda t: 2 if at(AMP, t) > 6 else 1
    row(f, ["load"], [load], bad, column=290); row(f, ["speed"], [lambda t: number(round(at(RPM, t) / 10) * 10, " rpm")], bad, column=290); row(f, ["current"], [lambda t: number(at(AMP, t), " A", 1)], bad, column=290); row(f, ["heat"], [lambda t: number(at(AMP, t) ** 2 * OHM, " W")], bad, column=290)
    heat = np.zeros(len(T))
    for i in range(1, len(T)): heat[i] = heat[i - 1] + DT * ((AMP[i] / STALL) ** 2 / 1.3 - heat[i - 1] / 1.3)
    pads = L[-1] / 15
    def pose(t):
        a = tau * at(TURNS, t) + radians(20); i = at(AMP, t); turn.matrix_world = W @ Matrix.Rotation(a, 4, "X"); brake.matrix_world = Matrix.Translation((0, -.35 * (1 - ease((i - FREE) / 1.2)), 0))
        u = (np.arange(15) * pads + at(FLOW, t)) % L[-1]; Q = np.stack([np.interp(u, L, XYZ[:, k]) for k in range(3)], 1); M = np.array(turn.matrix_world); Q = Q @ M[:3, :3].T + M[:3, 3]
        eye = np.array(f.camera.location) - Q; Q = Q + eye / np.linalg.norm(eye, axis=1)[:, None] * .05; dots.put(Q, np.clip(np.minimum(u, L[-1] - u) / .08, 0, 1))
        size = (.45 + .55 * i / STALL) * min(1, abs(sin(a)) / .25); y, z = (R * cos(a), R * sin(a)) if sin(a) > 0 else (-R * cos(a), -R * sin(a))      # the upper side is pushed to the front, the lower one to the back
        for g, s in zip(push, (1, -1)):
            [setattr(o, "hide_render", size < .02) for o in g.children]; g.matrix_world = Matrix.Translation((.05, s * y - s * .09, H + s * z)) @ Matrix.Rotation(pi if s > 0 else 0, 4, "Z") @ Matrix.Diagonal((1, max(size, 1e-3), 1, 1))
        q = float(np.interp(t, T, heat)); hot["Emission Color"].default_value = (1, .10, .01, 1); hot["Emission Strength"].default_value = 1.6 * q ** 2
    return pose
