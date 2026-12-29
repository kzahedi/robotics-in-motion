"""Inertial sensor as a chip (MEMS): a silicon plate on thin springs with finger combs shows acceleration; a vibrating mass is pushed sideways when the chip turns; adding up the turning drifts away.
Example values. Plate: resonance 5 kHz, gaps 2 micrometres, 100 fF on each side. Turning: 20 kHz, 5 micrometres to each side, the sideways resonance 1 kHz higher.
Fingers and gaps are drawn larger and fewer. The plate's movement is drawn 200 times larger than it is, compared with the gaps. The drift is 1.5 degrees per second, far more than in a good sensor."""
from math import cos, pi, radians, sin, tau
import bpy
import numpy as np
from mathutils import Matrix, Vector
from motion.light import BLUE, ORANGE, Ray, ease, glow
from motion.panel import Signal

SWAP, ADD, OUT = 12., 20.4, 28.6; BIAS = 1.5; Z, H = .26, .16      # when the second chip comes, when adding up starts and ends; height of the moving parts and their thickness
GAP, W = .10, .05; BIG = 200; SHAKE, SLOW = .15, 1.25      # in the film: gap, width of a finger, how much larger the movement is; the vibration and how often per second it is shown
soft = lambda u: (lambda q: q ** 3 * (10 - 15 * q + 6 * q * q))(min(1., max(0., u)))
def x(t): u = (t - 1.) / 9.8; return .48 * sin(tau * (t - 1.) / 1.96) * soft(u * 4) * (1 - soft((u - .75) * 4)) if 0 < u < 1 else 0.
def acc(t, h=.02): return (x(t + h) - 2 * x(t) + x(t - h)) / h / h
def moved(t): return -acc(t) / (tau * 5000) ** 2      # metres, against the chip
def farad(t): r = -moved(t) / 2e-6; return 100e-15 * (1 / (1 - r) - 1 / (1 + r))
def swing(t, a, b, deg, n): u = (t - a) / (b - a); return deg * sin(tau * n * u) * ease(u * 4) * (1 - ease((u - .75) * 4)) if 0 < u < 1 else 0.
def turn(t): return swing(t, 14., 20., 40, 1) + swing(t, ADD, OUT, 36, 2)
def rate(t, h=.02): return (turn(t + h) - turn(t - h)) / 2 / h      # degrees per second
def side(t): v = tau * 20e3 * 5e-6; return 2 * radians(rate(t)) * v / (2 * tau * 20e3 * tau * 1e3)      # metres, largest value of one vibration

class Beam:
    """A thin spring between two points that stay parallel: it bends when one of them moves sideways."""
    def __init__(s, f, m, w=.022, n=16):
        s.n, s.w = n, w; F = [(4 * i + a, 4 * i + (a + 1) % 4, 4 * i + 4 + (a + 1) % 4, 4 * i + 4 + a) for i in range(n - 1) for a in range(4)] + [(3, 2, 1, 0), tuple(4 * n - 4 + a for a in range(4))]
        s.m = bpy.data.meshes.new("beam"); s.m.from_pydata([(0, 0, 0)] * (4 * n), [], F); s.m.materials.append(m); s.o = bpy.data.objects.new("beam", s.m); f.scene.collection.objects.link(s.o)
    def put(s, a, b, along):
        """a, b: the ends (x, y); along: 0 if the beam lies along x, 1 along y."""
        u = np.linspace(0, 1, s.n); P = np.zeros((s.n, 2)); P[:, along] = a[along] + (b[along] - a[along]) * u; c = 1 - along; P[:, c] = a[c] + (b[c] - a[c]) * u * u * (3 - 2 * u); V = np.zeros((s.n, 4, 3))
        for k, (q, z) in enumerate(((-1, -1), (1, -1), (1, 1), (-1, 1))): V[:, k, :2] = P; V[:, k, c] += q * s.w / 2; V[:, k, 2] = Z + z * H / 2
        s.m.vertices.foreach_set("co", V.astype(np.float32).ravel()); s.m.update()

def build(f):
    f.seconds = 30.; chip = f.material("silicon", (.035, .06, .11), .5, .3); fixed = [f.material("comb", (.10, .45, .65), .1, .35, .1) for _ in range(2)]; B = lambda sx, sy, x0, y0, m, b=.008, z=Z, h=H: f.done(f.box((sx, sy, h), (x0, y0, z)), m, b)
    post = lambda sx, sy, x0, y0, m: B(sx, sy, x0, y0, m, .012, (Z + H / 2 + .1) / 2, Z + H / 2 - .1); base = lambda: B(2.9, 2.2, 0, 0, chip, .03, .06, .12)
    # the chip that feels acceleration
    X = [-.75, -.25, .25, .75]; plate = f.group(B(2.0, .46, 0, 0, f.MOVES, .012), *[B(W, .5, q, s * .46, f.MOVES) for q in X for s in (-1, 1)], *[B(.1, .08, s * 1.04, 0, f.MOVES) for s in (-1, 1)])
    combs = [B(W, .5, q + k * (GAP + W), s * .53, fixed[k > 0]) for q in X for s in (-1, 1) for k in (-1, 1)] + [post(.32, .14, q, s * .84, f.STILL) for q in X for s in (-1, 1)]
    ends = [(s * 1.1, r * .8) for s in (-1, 1) for r in (-1, 1)]; A = [Beam(f, f.PIN) for _ in ends]; one = f.group(base(), *combs, *[post(.2, .16, *e, f.STILL) for e in ends], *[b.o for b in A]); plate.parent = one
    # the chip that feels turning: a frame that vibrates along x carries a mass that can only move along y
    FX, FY = .68, .56; teeth = [-.36, -.18, 0, .18, .36]; frame = f.group(*[B(2 * FX, .09, 0, s * FY, f.DRIVEN) for s in (-1, 1)], *[B(.09, 2 * FY + .09, s * FX, 0, f.DRIVEN) for s in (-1, 1)], *[B(.32, .045, s * (FX + .19), q, f.DRIVEN) for s in (-1, 1) for q in teeth])
    mass = f.group(B(.92, .56, 0, 0, f.MOVES, .015), *[B(.08, .08, 0, s * .31, f.MOVES) for s in (-1, 1)]); C = [Beam(f, f.PIN) for _ in range(4)]; D = [Beam(f, f.PIN) for _ in range(4)]; corner = [(s, r) for s in (-1, 1) for r in (-1, 1)]
    two = f.group(base(), *[B(.32, .045, s * (FX + .42), q + .09, fixed[0]) for s in (-1, 1) for q in [-.54] + teeth], *[post(.12, 1.1, s * (FX + .62), 0, f.STILL) for s in (-1, 1)], *[post(.18, .14, s * FX, r * .98, f.STILL) for s, r in corner], *[b.o for b in C + D]); frame.parent = mass.parent = two
    c = bpy.data.curves.new("path", "CURVE"); c.dimensions = "3D"; c.bevel_depth = .011; n = 48; path = c.splines.new("POLY"); path.points.add(n - 1); c.materials.append(glow(f, BLUE, 4)[0]); trail = bpy.data.objects.new("path", c); f.scene.collection.objects.link(trail); trail.visible_shadow = False; trail.parent = two
    dot = f.done(f.ball(.04), glow(f, (1, 1, 1), 3)[0], 0); dot.visible_shadow = False; dot.parent = two; lines = [Ray(f, glow(f, q, 3)[0], .018) for q in (BLUE, ORANGE)]
    f.stage((0, 0, .12), 1.12, high=47, side=-72); f.heading("Inertial|sensor", "a silicon chip feels motion", "a real chip is a few mm wide,|its parts move nanometres"); trace = Signal(f, 160, BLUE, 5)
    # words
    part = lambda t: 0 if t < SWAP else 1 if t < ADD - .4 else 2; est = lambda t: turn(t) + BIAS * max(0., min(t, OUT) - ADD); on = lambda t: .6 < t < 11.2 or 12.6 < t < 29.; num = lambda v, u, d=0: (f"{v:.{d}f}" if abs(v) >= .5 * 10 ** -d else f"{0:.{d}f}").replace("-", "\u2212") + u
    def row(names, texts, state):
        y = f.row; f.row += 66; (a, ca), (b, cb) = f.word(96, y, "", 44, (.5, .5, .5), True), f.word(400, y, "", 44, (1, 1, 1)); grey = tuple(q * .6 for q in f.L["words"][:3])
        def update(t):
            i = part(t); a.data.body = names[i]; b.data.body = texts[i](t) if on(t) else "..."
            for q in (ca, cb): q[0].default_value = (*(grey, (.10, .68, .88), (1., .22, .04))[state(t) if on(t) else 0], 1)
        f.updates.append(update)
    row(("acceleration", "turning", "turning"), (lambda t: num(acc(t), " m/s²", 1), lambda t: num(rate(t), "°/s"), lambda t: num(rate(t), "°/s")), lambda t: 1)
    row(("plate moves", "vibration", "true angle"), (lambda t: num(moved(t) * 1e9, " nm", 1), lambda t: "20 kHz", lambda t: num(turn(t), "°")), lambda t: 1)
    row(("capacitance", "sideways", "added up"), (lambda t: num(farad(t) * 1e15, " fF", 2), lambda t: num(abs(side(t)) * 1e9, " nm", 1), lambda t: num(est(t), "°")), lambda t: 2 if part(t) == 2 and abs(est(t) - turn(t)) > 3 else 1)
    amp = lambda t: side(t) * 1e9 * .13; shake = lambda t: (SHAKE * sin(tau * SLOW * t), -amp(t) * cos(tau * SLOW * t))      # sideways: the Coriolis force is largest where the mass is fastest
    def pose(t):
        up1 = 1 - ease((t - 11.3) / .6) if t < 20 else ease((t - 29.4) / .6); up2 = ease((t - 11.9) / .6) * (1 - ease((t - 28.9) / .5)); down = lambda u: Vector((0, 0, -.6 * (1 - u)))
        for g, u in ((one, up1), (two, up2)): [setattr(o, "hide_render", u < .001) for o in g.children_recursive if o.type != "EMPTY"]
        one.matrix_world = Matrix.Translation(Vector((x(t), 0, 0)) + down(up1)); d = moved(t) / 2e-6 * GAP * BIG; plate.matrix_local = Matrix.Translation((d, 0, 0))
        for b, e in zip(A, ends): s = 1 if e[0] > 0 else -1; b.put((s * 1.1 + d, 0), e, 1)
        for m, s in zip(fixed, (-1, 1)): m.node_tree.nodes["Principled BSDF"].inputs["Emission Strength"].default_value = .1 + (2.2 * max(0., s * d / GAP) if t < SWAP else 0)
        a = turn(t); two.matrix_world = Matrix.Translation(down(up2)) @ Matrix.Rotation(radians(a), 4, "Z"); sx, sy = shake(t); frame.matrix_local = Matrix.Translation((sx, 0, 0)); mass.matrix_local = Matrix.Translation((sx, sy, 0))
        for b, (s, r) in zip(C, corner): b.put((s * FX + sx, r * (FY + .04)), (s * FX, r * .93), 1)
        for b, (s, r) in zip(D, corner): b.put((sx, r * .36 + sy), (sx + s * (FX - .04), r * .36), 0)
        P = np.array([(*shake(t - k / SLOW / (n - 1)), Z + H / 2 + .02, 1) for k in range(n)]); path.points.foreach_set("co", P.astype(np.float32).ravel()); c.update_tag(); dot.matrix_local = Matrix.Translation((sx, sy, Z + H / 2 + .03)); hide = up2 < .999
        if hide: trail.hide_render = dot.hide_render = True
        for r, v in zip(lines, (a, est(t))):
            if ADD - .2 < t < OUT + .2: q = Vector((cos(radians(v)), sin(radians(v)), 0)) * 1.75; r.put(Vector((0, 0, .52)) - q, Vector((0, 0, .52)) + q)
            else: r.hide()
        T = np.linspace(t - 3, t, 160); i = part(t); trace.o.hide_render = i == 2 or not on(t); start = .6 if i == 0 else 12.6
        trace.put(np.linspace(96, 560, 160), [1018 - (36 * farad(q) / 1.2e-15 if i == 0 else 32 * shake(q)[1] / .1) * (q > start) for q in T])
    return pose
