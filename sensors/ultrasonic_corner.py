"""Three special cases for an ultrasonic sensor: a corner sends the sound back even if it is turned; soft foam swallows it; and an object that is too close is not heard, because the sensor is still sending."""
from math import cos, pi, radians, sin
import numpy as np
from mathutils import Matrix
from motion.light import ease
from motion.waves import BLUE, YELLOW, Sheet, Wall, field, line, paint, pulse, sensor

METRE, WAY = 3.6, 3.6 / 2.6; S, Z = (-1.8, 0.), .62; X, TURN, W = .45, radians(22), 1.35; LONG, SEND = 5.6, .8; CASES = ("corner", "soft foam", "too close"); NEAR = .02 * METRE; SOFT = .04      # place of the corner and how much it is turned; the object that is too close; share of the sound that foam sends back
a1, a2 = TURN + pi / 4, TURN - pi / 4      # the two walls of the corner stand at right angles
def build(f):
    f.seconds = LONG * 3; sensor(f, (S[0] - .12, 0, Z)); sheet = Sheet(f, -2., 2.1, -1.9, 1.9, Z); case = lambda t: min(2, int(t / LONG)); u = lambda t: t - case(t) * LONG
    foam = f.material("foam", (.16, .17, .20), 0, 1.); parts = []
    d1, d2 = np.array([-sin(a1), cos(a1)]), np.array([-sin(a2), cos(a2)]); d1 = d1 * np.sign(d1 @ (-1, 0)); d2 = d2 * np.sign(d2 @ (-1, 0)); G = []
    for d in (d1, d2): b = f.done(f.box((W, .1, 1.2), (W / 2, 0, .6)), f.STILL, .012); G.append((b, d))
    corner = f.group(*[b for b, _ in G])
    for b, d in G: n = np.array([-d[1], d[0]]); n = n if n @ (1, 0) > 0 else -n; o = np.array([X, 0]) + n * .05; b.matrix_world = Matrix.Translation((*o, 0)) @ Matrix.Rotation(float(np.arctan2(d[1], d[0])), 4, "Z") @ Matrix.Translation((W / 2, 0, .6)); 
    pad = [f.done(f.box((.14, 2., 1.2), (X + .17, 0, .6)), f.STILL, .012)]
    for i in range(9):
        for j in range(5): bpy_cone(f, (X + .1, -.88 + .22 * i, .14 + .23 * j), foam, pad)
    soft = f.group(*pad); close = f.group(f.done(f.box((.12, 1.2, 1.15), (S[0] + NEAR + .12 + .06, 0, .575)), f.STILL, .015), f.done(f.box((.4, 1.2, .05), (S[0] + NEAR + .3, 0, .025)), f.STILL, .012)); groups = (corner, soft, close); base = [Matrix(o.matrix_world) for o in corner.children]
    f.stage((0, 0, .35), 1.3, high=48, side=-112); f.heading("Special|echoes", "corners, foam, and very close", "a corner sends sound back,|foam swallows it"); BACK = 2 * (X - S[0]) / WAY; when = (BACK, BACK, 1.2); known = lambda t: SEND + when[case(t)] <= u(t) < 4.9
    line(f, "object", lambda t: CASES[case(t)], lambda t: 1, 270); line(f, "true", lambda t: f"{(X - S[0]) / METRE * 100 if case(t) < 2 else 2:.0f} cm", lambda t: 1, 270); line(f, "sensor", lambda t: "..." if not known(t) else f"{(X - S[0]) / METRE * 100:.0f} cm" if case(t) == 0 else "no echo" if case(t) == 1 else "still sending", lambda t: 0 if not known(t) else 1 if case(t) == 0 else 2, 270)
    P, Q = (np.stack([sheet.X, sheet.Y], -1) - (X, 0)) @ d1, (np.stack([sheet.X, sheet.Y], -1) - (X, 0)) @ d2; inside = (P > 0) & (Q > 0); C = np.array([X, 0.]); w1, w2 = Wall(*(C + d1 * W / 2), half=W / 2), Wall(*(C + d2 * W / 2), half=W / 2)
    for w, d in ((w1, d2), (w2, d1)): w.n = d / np.hypot(*d)
    far = 2 * C - np.array(S); p0, q0 = (far - C) @ d1, (far - C) @ d2; at1 = p0 - q0 * (P - p0) / np.where(Q == q0, 1, Q - q0); at2 = q0 - p0 * (Q - q0) / np.where(P == p0, 1, P - p0); twice = (np.abs(at1) < W) & (np.abs(at2) < W);      # sound that hits both walls: both places must lie on the walls
    def pose(t):
        i, v = case(t), u(t); up = ease(v / .5) * (1 - ease((v - 5.1) / .5))
        for k, g in enumerate(groups): h = up if k == i else 0; g.matrix_world = Matrix.Translation((0, 0, -1.4 * (1 - h))); [setattr(o, "hide_render", h < .01) for o in g.children]
        w = (v - SEND) * WAY; k = 1 - ease((v - SEND - 3.75) / .3); L = []
        if w > 0 and i == 0:
            o = pulse(sheet.X, sheet.Y, S, 0., w); block = w1.through(sheet.X, sheet.Y, S) | w2.through(sheet.X, sheet.Y, S); L.append((np.where(block, 0, o) * k, BLUE)); e = 0 * sheet.X
            for q, o2 in ((w1, w2), (w2, w1)): m = q.mirror(S); e = e + np.where((q.side(sheet.X, sheet.Y) > 0) & q.through(sheet.X, sheet.Y, m) & ~o2.through(sheet.X, sheet.Y, m), pulse(sheet.X, sheet.Y, m, q.turned(0.), w), 0)
            A = np.hypot(sheet.X - far[0], sheet.Y - far[1]); e = e + np.where(inside & twice, pulse(sheet.X, sheet.Y, far, pi, w), 0); L.append((np.clip(e, 0, 1) * k, YELLOW))
        elif w > 0 and i == 1: o, e = field(sheet.X, sheet.Y, S, 0., w, Wall(X, half=1.)); L += [(o * k, BLUE), (e * SOFT * k, YELLOW)]
        elif w > 0: o, e = field(sheet.X, sheet.Y, S, 0., w, Wall(S[0] + NEAR + .12, half=.6)); L += [(o * k, BLUE), (e * k * (sheet.X > S[0] - .2), YELLOW)]
        paint(sheet, L)
    return pose
def bpy_cone(f, at, m, out):
    import bpy
    bpy.ops.mesh.primitive_cone_add(vertices=4, radius1=.15, depth=.2, location=at, rotation=(0, -pi / 2, 0)); o = bpy.context.object; bpy.ops.object.transform_apply(location=False); out.append(f.done(o, m, 0))
