"""Servo: motor, gears, angle sensor and controller in one housing. The controller compares the angle it should have with the angle it has, and turns the motor until both are the same. If the arm is blocked, it keeps pushing with full current, and the motor gets hot.
The movement is calculated from the controller, the motor's largest current and its largest speed. Two gear stages are drawn (6.25 : 1); real servos have more."""
from math import cos, pi, radians, sin, tau
import numpy as np
from mathutils import Matrix
from motion.gears import gear
from motion.light import BLUE, YELLOW, ease, glow
from motion.panel import Signal, number, row

END = 19.; T = np.linspace(0, END, 9501); DT = T[1] - T[0]; M, A, B = .055, 12, 30; D = (A + B) * M / 2; XM, XG, XO = -1.55, -1.55 + D, -1.55 + 2 * D; ZA, ZB = 1.18, 1.44; ARM = 1.72; REACH = .95; WALL = 10.
MOST, FASTEST = 2.5, 36.      # amperes, degrees per second
goal = lambda t: 0. if t < .8 else 50. if t < 4.2 else -35. if t < 8.2 else 50. if t < 16. else 0.
post = lambda t: 3.4 * (1 - ease((t - 7.) / 1.) + ease((t - 13.4) / 1.3))      # how high the obstacle hangs
def simulate():
    q, w, Q, I = 0., 0., [], []
    for t in T:
        i = min(MOST, max(-MOST, .16 * (goal(t) - q) - .035 * w)); i -= MOST * w / FASTEST; w += DT * 110 * i; q += w * DT      # a turning motor works against its own current: fast means little current, held means most
        if post(t) < ARM + .1 and q > WALL and t > 8.2: q, w = WALL, 0.
        Q.append(q); I.append(i)
    return np.array(Q), np.array(I)
ANGLE, AMP = simulate(); at = lambda A_, t: float(np.interp(t, T, A_)); HEAT = np.zeros(len(T))
for k in range(1, len(T)): HEAT[k] = HEAT[k - 1] + DT * ((AMP[k] / MOST) ** 2 - HEAT[k - 1]) / 1.4
stuck = lambda t: 9.6 < t < 14.4 and abs(at(AMP, t)) > 2.4 and abs(at(ANGLE, t) - WALL) < .6

def build(f):
    f.seconds = END; dark = f.material("dark", (.03, .032, .04), .2, .45); board = f.material("board", (.02, .16, .10), .1, .4); brass = f.material("brass", (.75, .52, .18), .9, .3); can = f.material("can", (.34, .37, .42), .8, .3); hot = can.node_tree.nodes["Principled BSDF"].inputs
    f.done(f.box((3.7, 1.5, .1), ((XM + XO) / 2 + .02, 0, .05)), f.STILL, .03); plate = f.box((3.6, .5, .06), ((XM + XO) / 2 + .02, 0, 1.0)); f.done(plate, f.STILL, .02)
    for x in (XM - .52, XO + .55): f.done(f.cylinder(.06, .92, (x, .0, .54)), f.PIN, .006)
    f.done(f.cylinder(.40, .74, (XM, 0, .58)), can, .03); f.done(f.cylinder(.14, .06, (XM, 0, .18)), dark, .01)
    f.done(f.cylinder(.34, .26, (XO, 0, .80)), dark, .015); track = f.done(f.cut(f.cylinder(.35, .05, (XO, 0, .80)), f.cylinder(.33, .2, (XO, 0, .80))), glow(f, BLUE, 1.2)[0], 0)      # the angle sensor below the output
    f.done(f.box((.95, .8, .04), (XG + .02, -.12, .30)), board, .008); f.done(f.box((.34, .34, .07), (XG, -.16, .355)), dark, .008)
    for x, y in ((-.32, .12), (.33, .1), (.3, -.36), (-.33, -.36)): f.done(f.box((.12, .08, .06), (XG + .02 + x, y - .02, .35)), brass, .006)
    import bpy
    def cable(P, m, r=.022):
        c = bpy.data.curves.new("cable", "CURVE"); c.dimensions = "3D"; c.bevel_depth = r; c.bevel_resolution = 4; s = c.splines.new("BEZIER"); s.bezier_points.add(len(P) - 1)
        for p, q in zip(s.bezier_points, P): p.co = q; p.handle_left_type = p.handle_right_type = "AUTO"
        c.materials.append(m); o = bpy.data.objects.new("cable", c); f.scene.collection.objects.link(o)
    for d in (0, .07): cable([(XM + .38, -.12 - d, .40), (XM + .56, -.2 - d, .38), (XG - .40, -.22 - d, .345)], f.MOVES); cable([(XO - .30, -.16 - d, .74), (XO - .5, -.24 - d, .45), (XG + .44, -.22 - d, .345)], f.material("signal", (.05, .45, .70), 0, .4))
    pinion = f.group(*gear(f, A, M, .2, .05, f.MOVES), f.done(f.cylinder(.05, .5, (0, 0, -.02)), f.PIN, .005))
    middle = f.group(*gear(f, B, M, .16, .06, f.MOVES, 5)); small = f.group(*gear(f, A, M, .34, .05, f.MOVES), f.done(f.cylinder(.05, .72, (0, 0, -.12)), f.PIN, .005))
    out = f.group(*gear(f, B, M, .16, .08, f.DRIVEN, 5)); arm = f.group(f.done(f.join(f.cylinder(.19, .11, (0, 0, 0)), f.box((REACH, .17, .11), (REACH / 2, 0, 0)), f.cylinder(.085, .11, (REACH, 0, 0))), f.DRIVEN, .012), f.done(f.cylinder(.08, 1.0, (0, 0, -.40)), f.PIN, .006))
    aim = f.group(f.done(f.box((.42, .035, .035), (REACH + .42, 0, 0)), glow(f, BLUE, 3.)[0], .004))
    a = radians(WALL) + np.arcsin((.085 + .13) / (REACH - .1)); wall = f.group(f.done(f.cylinder(.13, 2.05, (XO + (REACH - .1) * cos(a), (REACH - .1) * sin(a), 1.025)), f.PIN, .015))
    f.stage((.18, 0, 1.0), 1.36, high=33, side=-66, floor=3000); f.heading("Servo", "motor + gears + sensor + controller", "closed loop: the controller turns|the motor until the error is zero")
    bad = lambda t: 2 if stuck(t) else 1
    row(f, ["target"], [lambda t: number(goal(t), "°")], lambda t: 1, column=330); row(f, ["actual"], [lambda t: number(at(ANGLE, t), "°")], bad, column=330); row(f, ["current"], [lambda t: number(abs(at(AMP, t)), " A", 1) + (" (stalled)" if stuck(t) else "")], bad, column=330)
    S = Signal(f, 400, BLUE), Signal(f, 400, YELLOW); X = np.linspace(0, 1, 400); G = np.array([goal(t) for t in T]); q0 = pi + pi / B
    def pose(t):
        o = radians(at(ANGLE, t)); g = -o * B / A; m = -g * B / A
        for part, x, z, r in ((pinion, XM, ZA, m), (middle, XG, ZA, q0 + g), (small, XG, ZB - .02, g), (out, XO, ZB, q0 + o), (arm, XO, ARM, o), (aim, XO, ARM, radians(goal(t)))): part.matrix_world = Matrix.Translation((x, 0, z)) @ Matrix.Rotation(r, 4, "Z")
        h = post(t); wall.matrix_world = Matrix.Translation((0, 0, h)); wall.children[0].hide_render = h > 3.39
        q = at(HEAT, t); hot["Emission Color"].default_value = (1, .10, .01, 1); hot["Emission Strength"].default_value = 1.3 * q ** 2
        past = (t - 6 * (1 - X)) % END
        for s, V in zip(S, (G, ANGLE)): s.put(96 + 560 * X, 985 - 1.15 * np.interp(past, T, V))
    return pose
