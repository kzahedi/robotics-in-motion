"""Stepper motor: each pulse switches to the next pair of coils and turns the rotor by one step, here 15 degrees. Counting the pulses gives the angle, without a sensor. If the pulses come too fast, the rotor cannot follow, loses steps, and nobody notices. The way back to the stop makes the count right again.
The movement is calculated from the pull of the coils, inertia and friction."""
from math import cos, pi, radians, sin, tau
import numpy as np
from mathutils import Matrix
from motion.light import ease
from motion.panel import number, row

C = (0, 0, 1.42); END = 19.; T = np.linspace(0, END, 9501); DT = T[1] - T[0]; STEP = 15.; SLOW = [(1. + .62 * k, k + 1) for k in range(8)]      # (time, step number)
W0, DAMP = tau * 3.2, 10.      # how quickly the rotor swings into place
def pulses(rate): return SLOW + [(8.4 + k / rate, 9 + k) for k in range(12)]
HOME = 14.6; HOMING = .11      # at HOME it drives back to the stop, one step every HOMING seconds
def simulate(rate):
    P = pulses(rate); last = P[-1][1]; back = [(HOME + HOMING * k, last - 1 - k) for k in range(last)]; P = P + back; tm = np.array([p[0] for p in P]); n = np.array([0] + [p[1] for p in P]); goal = n[np.searchsorted(tm, T, side="right")] * STEP; q, w, Q = 0., 0., []
    for g in goal:
        w += DT * (-W0 ** 2 * 60 / tau * sin(radians(6 * (q - g))) * 1. - DAMP * w * 1.); q += w * DT      # the pull repeats every 60 degrees, one tooth of the rotor
        if q < 0: q, w = 0., -w * .15      # the stop
        Q.append(q)
    return goal, np.array(Q)
def lost(rate): g, q = simulate(rate); i = np.searchsorted(T, HOME - .2); return g[i] - q[i]
RATE = next(r for r in np.arange(8, 40, .5) if lost(r) > 50); GOAL, ANGLE = simulate(RATE)
at = lambda A, t: float(np.interp(t, T, A)); step_at = lambda t: GOAL[min(len(T) - 1, int(t / DT + 1e-6))]
if __name__ != "__main__": print("rate", RATE, "lost", lost(RATE), "end", ANGLE[-1], GOAL[-1])

def put(o, M): o.matrix_world = M @ Matrix.Translation(o.location)      # turns a part around the centre, with the place it was made at
def build(f):
    f.seconds = END; W = Matrix.Translation(C); f.done(f.box((1.9, 1.1, .12), (0, .1, .06)), f.STILL, .02); f.done(f.box((1.2, .5, .25), (0, .1, .18)), f.STILL, .02)
    ring = f.cut(f.cylinder(1.26, .5, C, "y", 160), f.cylinder(1.08, .9, C, "y", 160)); f.done(ring, f.STILL, .008); coils = []
    for k in range(8):
        a = k * tau / 8 + pi / 2; R = W @ Matrix.Rotation(-a, 4, "Y"); b = f.box((.42, .5, .27), (.90, 0, 0)); put(b, R); b = f.cut(b, f.cylinder(.71, .9, C, "y", 160)); f.done(b, f.STILL, .006); m = f.material("coil", (.95, .30, .08), .6, .32)
        for j in range(5): o = f.cut(f.box((.044, .74, .42), (.815 + .05 * j, 0, 0)), f.box((.2, .51, .28), (.815 + .05 * j, 0, 0))); f.done(o, m, .016); put(o, R)
        coils.append(m.node_tree.nodes["Principled BSDF"].inputs)
    iron = f.material("iron", (.60, .62, .66), .8, .3); body = f.cylinder(.46, .46, axis="y", corners=160)
    for k in range(6): a = k * tau / 6; b = f.box((.4, .46, .25), (.50, 0, 0)); put(b, Matrix.Rotation(-a, 4, "Y")); body = f.join(body, b)
    body = f.cut(body, f.cut(f.cylinder(1.2, .9, axis="y", corners=160), f.cylinder(.695, 1.2, axis="y", corners=160)))
    hand = f.done(f.join(f.cylinder(.14, .10, (0, -.42, 0), "y"), f.box((.62, .08, .10), (.31, -.42, 0))), f.DRIVEN, .012); turn = f.group(f.done(body, f.MOVES, .01), f.done(f.cylinder(.07, 1.1, (0, -.1, 0), "y"), f.PIN, .008), hand)
    f.done(f.cylinder(.045, .34, (C[0] + .54 * cos(pi / 2 + .20), -.40, C[2] + .54 * sin(pi / 2 + .20)), "y"), f.PIN, .008); f.done(f.box((.09, .06, .80), (C[0] + .54 * cos(pi / 2 + .20), -.585, C[2] + .54 * sin(pi / 2 + .20) + .36)), f.PIN, .008); f.done(f.box((.09, .34, .06), (C[0] + .54 * cos(pi / 2 + .20), -.45, C[2] + .54 * sin(pi / 2 + .20) + .76)), f.PIN, .008)
    f.stage((0, 0, 1.36), 1.16, high=14, side=-72, floor=3000); f.heading("Stepper", "one pulse, one step", "open loop: counting steps gives|the angle, without a sensor")
    homing = lambda t: t >= HOME; wrong = lambda t: abs(step_at(t) - at(ANGLE, t)) > 20 and not homing(t); ready = lambda t: t < 1 or t > HOME + HOMING * 21
    row(f, ["pulses"], [lambda t: "homing" if homing(t) and not ready(t) else "0" if homing(t) else number(step_at(t) / STEP) + (" (too fast)" if t > 8.4 else "")], lambda t: 2 if wrong(t) else 1, column=330); row(f, ["target"], [lambda t: number(step_at(t), "°") if not homing(t) else "0°"], lambda t: 1, column=330); row(f, ["actual"], [lambda t: number(at(ANGLE, t), "°")], lambda t: 2 if wrong(t) else 1, column=330)
    def pose(t):
        q = at(ANGLE, t); turn.matrix_world = W @ Matrix.Rotation(-pi / 2 + radians(q), 4, "Y"); on = int(round(step_at(t) / STEP)) * 3 % 4      # clockwise 15 degrees: the next pair of coils stands 45 degrees the other way
        for k, m in enumerate(coils): s = 1. if k % 4 == on else 0.; m["Emission Color"].default_value = (1, .32, .03, 1); m["Emission Strength"].default_value = 2.4 * s
    return pose
