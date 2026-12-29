"""Brushless motor: magnets turn, coils stand still. Electronics feed three groups of coils, one after the other, so the field turns and pulls the magnets along. For this it must know where the rotor is. If it only guesses, a load makes the rotor fall out of step.
The coil's colour is the pole it shows to the rotor: red pulls blue, blue pulls red. The movement in the second part is calculated from torque, inertia and friction."""
from math import cos, pi, radians, sin, tau
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, PINK, YELLOW, ease
from motion.panel import Signal, label, number, row

C = (0, 0, 1.42); END = 20.; RATE = .3; T = np.linspace(0, END, 10001); DT = T[1] - T[0]; LOSE, BACK = 12.1, 17.3      # turns per second in the film; when the load comes in part 2, when the angle is known again
SPLIT = 10.
def load(t): return .55 * (ease((t - 6.7) / .5) - ease((t - 8.9) / .5)) + .55 * (ease((t - LOSE) / .5) - ease((t - 16.4) / .5))
def simulate():
    """q: the rotor (radians), p: the electrical angle of the field. The field pulls with m sin(p - 2 q), m is the strength of the current."""
    w0 = tau * RATE; J, D, M = .035, .05, .5; q, w, late = 0., w0, 0.; Q, F, W, A = [], [], [], []; p = pi / 2; calm = np.arcsin(D * w0 / M)
    for t in T:
        if t < SPLIT or t > BACK:      # a quarter period ahead, and only as strong as needed to keep the speed
            ahead = pi / 2 + (calm - pi / 2) * ease((t - SPLIT + .9) / .9) * (t < SPLIT); need = min(1.2 if t < SPLIT else .45, max(.0, D * w0 + load(t) + .9 * (w0 - w))); m = need / sin(ahead); torque = need; late = late * (1 - 6 * DT) if t > BACK else 0.; p = 2 * q + ahead + late
        else: p += 2 * w0 * DT; m = M; torque = m * sin(p - 2 * q); late = (p - 2 * q - pi / 2 + pi) % tau - pi      # turns on as if nothing had happened
        w += DT / J * (torque - load(t) * np.tanh(w * 6) - D * w); q += w * DT; Q.append(q); F.append(p); W.append(w); A.append(m)
    return tuple(np.array(x) for x in (Q, F, W, A))
ANGLE, FIELD, OMEGA, AMP = simulate(); k = round(ANGLE[-1] / pi) * pi / ANGLE[-1]; FIELD = pi / 2 + (FIELD - pi / 2) * k; ANGLE = ANGLE * k      # after half a turn four poles look the same
print("stretched by", round(k, 3))
at = lambda A, t: float(np.interp(t, T, A)); SMOOTH = np.convolve(np.pad(OMEGA, 200, "edge"), np.ones(401) / 401, "valid")

def put(o, M): o.matrix_world = M @ Matrix.Translation(o.location)      # turns a part around the centre, with the place it was made at
def build(f):
    f.seconds = END; W = Matrix.Translation(C); red, blue = f.material("north", (.70, .06, .08), .1, .38), f.material("south", (.05, .16, .55), .1, .38); dark = f.material("dark", (.03, .032, .04), .3, .45)
    f.done(f.box((1.9, 1.1, .12), (0, .1, .06)), f.STILL, .02); f.done(f.box((1.2, .5, .25), (0, .1, .18)), f.STILL, .02)
    ring = f.cut(f.cylinder(1.26, .6, C, "y", 160), f.cylinder(1.06, .9, C, "y", 160)); tips = f.cut(f.cylinder(.78, .6, C, "y", 160), f.cylinder(.70, .9, C, "y", 160)); teeth = []; coils = []
    for k in range(6):
        a = k * tau / 6 + pi / 2; R = W @ Matrix.Rotation(-a, 4, "Y"); b = f.box((.40, .6, .19), (.90, 0, 0)); put(b, R); teeth.append(b)
        slot = f.box((.30, .9, .13), (.74, 0, 0)); put(slot, W @ Matrix.Rotation(-(a + tau / 12), 4, "Y")); tips = f.cut(tips, slot)
        m = f.material("coil", (.3, .3, .3), .3, .35); turns = []
        for j in range(5): o = f.cut(f.box((.044, .84, .40), (.825 + .05 * j, 0, 0)), f.box((.2, .61, .20), (.825 + .05 * j, 0, 0))); f.done(o, m, .016); put(o, R); turns.append(o)
        coils.append(m.node_tree.nodes["Principled BSDF"].inputs)
    iron = f.material("stator", (.10, .11, .135), .6, .42)
    for o in (ring, tips, *teeth): f.done(o, iron, .008)
    rotor = [f.done(f.cylinder(.44, .56, axis="y"), dark, .008), f.done(f.cylinder(.07, 1.5, (0, -.1, 0), "y"), f.PIN, .008)]
    for k in range(4):
        o = f.cut(f.cylinder(.655, .56, axis="y", corners=160), f.cylinder(.44, .9, axis="y", corners=160))
        for s in (1, -1): c = f.box((2, 1.2, 1), (0, 0, s * .5)); c.matrix_world = Matrix.Rotation(-(k * pi / 2 + s * radians(42)), 4, "Y") @ Matrix.Translation((0, 0, s * .5)); o = f.cut(o, c)
        rotor.append(f.done(o, (red, blue)[k % 2], .01))
    rotor += [f.done(f.cylinder(.2, .3, (0, -.62, 0), "y"), f.DRIVEN, .015), f.done(f.box((.26, .06, .07), (.20, -.79, 0)), f.DRIVEN, .01)]; turn = f.group(*rotor)
    shoe = f.group(f.done(f.cut(f.box((.34, .2, .2), (0, -.62, C[2] - .24)), f.cylinder(.205, .6, (0, -.62, C[2]), "y")), f.PIN, .01), f.done(f.box((.13, .13, 1.05), (0, -.62, C[2] - .82)), f.PIN, .01))
    for k in range(6): a = k * tau / 6 + pi / 2; o = label(f, "ABC"[k % 3], (1.16 * cos(a), -.306, C[2] + 1.16 * sin(a) - .01), .19, f.flat((PINK, YELLOW, BLUE)[k % 3], 2.2)); o.rotation_euler = (pi / 2, 0, 0)
    f.stage((0, 0, 1.36), 1.16, high=14, side=-72, floor=3000); f.heading("Brushless", "the field turns, the magnets follow", "electronic commutation: phases|A, B, C are switched in turn")
    known = lambda t: t < SPLIT or t > BACK; lost = lambda t: not known(t) and at(SMOOTH, t) < .5 * tau * RATE; st = lambda t: 2 if lost(t) else 1
    row(f, ["rotor angle"], [lambda t: "measured" if known(t) else "not measured"], lambda t: 1 if known(t) else 2, column=360); row(f, ["load"], [lambda t: "wheel braked" if load(t) > .1 else "none"], lambda t: 1, column=360); row(f, ["speed"], [lambda t: "lost sync" if lost(t) else number(round(at(SMOOTH, t) / (tau * RATE) * 30) * 100, " rpm")], st, column=360)
    S = [Signal(f, 240, c) for c in (PINK, YELLOW, BLUE)]
    amp = lambda t: .4 + .9 * at(AMP, t); X = np.linspace(0, 1, 240)
    def currents(t): p = at(FIELD, t); return [amp(t) * cos(p + pi - k * tau * 2 / 6) for k in range(3)]      # tooth k stands at the electrical angle 120 k
    def pose(t):
        turn.matrix_world = W @ Matrix.Rotation(-(at(ANGLE, t) + pi / 2), 4, "Y"); I = currents(t)
        for k, m in enumerate(coils):
            i = I[k % 3]; u = min(1, abs(i)); c = (.95, .05, .06) if i > 0 else (.04, .22, .95); g = .16; m["Base Color"].default_value = (*(g * (1 - u) + c[j] * u for j in range(3)), 1); m["Emission Color"].default_value = (*c, 1); m["Emission Strength"].default_value = 1.1 * u ** 2
        shoe.matrix_world = Matrix.Translation((0, 0, -.16 * (1 - min(1, load(t) / .5))))
        past = (t - 2.5 * (1 - X)) % END; J = np.array([currents(q) for q in past])
        for k, s in enumerate(S): s.put(96 + 560 * X, 980 - 62 * J[:, k])
    return pose
