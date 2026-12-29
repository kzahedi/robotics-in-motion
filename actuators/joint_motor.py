"""Two motors for the joint of a humanoid: a large motor with a low gear (8 : 1) and a small one with a high gear (100 : 1). Pushed from outside, the low gear gives way, the high gear does not. When something hits the arm, the high gear takes most of the shock itself, because the spinning mass of the motor counts 100 x 100 times.
Calculated: arm of 30 cm with 0.03 kg m2, motors with 0.0001 kg m2, a controller that acts like a spring of 10 Nm per radian, 8 Nm friction in the high gear; a ball of 1 kg falls 25 cm. The hit is shown 8 times slower."""
from math import cos, degrees, pi, radians, sin, tau
import numpy as np
from mathutils import Matrix
from motion.gears import gear, ring
from motion.hand import THICK
from motion.light import ease
from motion.panel import label, number, row

END = 20.; L, ARM, ROTOR, KP = .30, .03, 1e-4, 10.; G = 9.81; RATIO, RUB = (8, 100), (.15, 8.); U = 1.1 / L; SLOW = 8.; HIT = 11.2; FALL = .25      # U: how long a metre is drawn
def strike(n, rub):
    """The ball hits the arm: time, angle of the arm (down), height of the ball above the resting arm, torque in the gear."""
    I = ARM + ROTOR * n * n; dt = 2e-5; q = w = 0.; y, v = 0., -(2 * G * FALL) ** .5; Q, Y, M = [], [], []
    for k in range(int(.55 / dt)):
        x = L * sin(q) + y; f = max(0., -3e4 * x - 60. * (L * w * cos(q) + v)) if x < 0 else 0.; drive = -KP * q - .25 * w; a0 = f * L * cos(q) + drive; fr = min(rub, abs(a0)) * np.sign(a0) if abs(w) < 1e-3 else rub * np.sign(w); a = (a0 - fr) / I
        M.append(ROTOR * n * n * a - drive + fr); w2 = w + a * dt; w = 0. if w * w2 < 0 and abs(a0) < rub else w2; q += w * dt; v += (f / 1. - G) * dt; y += v * dt; Q.append(q); Y.append(y)
    return np.arange(len(Q)) * dt, np.array(Q), np.array(Y), max(np.abs(M))
HITS = [strike(n, r) for n, r in zip(RATIO, RUB)]; SHOCK = [h[3] for h in HITS]; print("blocked: shock", [round(s) for s in SHOCK], "angle", [round(degrees(h[1].max())) for h in HITS])
PUSH = 20.; give = [next(q for q in np.linspace(0, 1.4, 2000) if KP * q + r >= PUSH * L * cos(q)) for r in RUB]
press = lambda t: ease((t - 2.4) / 1.8) - ease((t - 5.6) / 1.6); fell = lambda t: (t - HIT) / SLOW; CATCH = [float(h[0][np.argmax((h[2] > .06) & (h[0] > .05))]) if ((h[2] > .06) & (h[0] > .05)).any() else .5 for h in HITS]
def angle(i, t):
    s = fell(t)
    if s <= 0: return give[i] * press(t)
    T, Q = HITS[i][:2]; return float(np.interp(s, T, Q)) * (1 - ease((t - 14.6) / 1.4))
def height(i, t):
    """The ball: waits above, falls, hits, is lifted away."""
    s = fell(t); up = 3.0 * (1 - ease((t - 7.6) / 1.8) + ease((t - 14.4) / 1.8))
    if s <= 0: u = max(0., (2 * FALL / G) ** .5 + s); return FALL - G / 2 * u ** 2 + up / U
    return float(np.interp(s, HITS[i][0], HITS[i][2])) + up / U

def build(f):
    f.seconds = END; X, H, M = (-1.55, .50), 1.30, .0100; s, p, r = 12, 36, 84; d = (s + p) * M / 2; UP = Matrix.Rotation(pi / 2, 4, "X"); f.done(f.box((4.2, 1.1, .1), (.10, 0, .05)), f.STILL, .03); dark = f.material("dark", (.03, .032, .04), .2, .45); units = []
    for i, x in enumerate(X):
        f.done(f.box((.42, .34, H - .4), (x, .34, (H - .4) / 2 + .08)), f.STILL, .02); C = Matrix.Translation((x, 0, H)) @ UP
        if i == 0:
            f.done(f.cylinder(.56, .26, (x, .30, H), "y", 128), dark, .02); hold = f.group(ring(f, r, M, .16, .54, f.STILL)); hold.matrix_world = C @ Matrix.Rotation(pi / r, 4, "Z")
            sun = f.group(*gear(f, s, M, .16, .02, f.MOVES)); planets = [f.group(*gear(f, p, M, .16, .05, f.MOVES, 4)) for _ in range(3)]
        else:
            f.done(f.cylinder(.27, .62, (x, .50, H), "y", 128), dark, .02); f.done(f.cylinder(.44, .24, (x, .06, H), "y", 160), f.STILL, .02)
            fine = f.group(*gear(f, 100, .0074, .05, .05, f.MOVES)); fine.matrix_world = C @ Matrix.Translation((0, 0, .09))
        arm = f.group(f.done(f.join(f.cylinder(.13, .12, (0, -.19, 0), "y"), f.box((1.1, .12, .13), (.55, -.19, 0)), f.cylinder(.105, .12, (1.1, -.19, 0), "y")), f.DRIVEN, .012), f.done(f.cylinder(.05, .3, (0, -.12, 0), "y"), f.PIN, .006))
        stamp = f.group(f.done(f.box((.16, .20, .16), (0, -.19, .08)), f.PIN, .015), f.done(f.cylinder(.03, 5, (0, -.19, 2.64)), f.PIN, .004)); b = f.group(f.done(f.ball(.17, (0, -.19, .17)), f.material("ball", (.55, .57, .62), .1, .35), 0), f.done(f.cylinder(.012, 6, (0, -.19, 3.32)), f.PIN, 0)); units.append((x, C, arm, stamp, b))
        o = label(f, f"{RATIO[i]} : 1", (x, .165, .52), (.17, .13)[i], f.flat((1, 1, 1), 1.2)); o.rotation_euler = (pi / 2, 0, 0)
    f.stage((.12, 0, 1.42), 1.36, high=13, side=-78, floor=3000); f.heading("Quasi-direct|drive", "low or high gear ratio", "only the low gear ratio|is backdrivable")
    phase = lambda t: 1 if 2.6 < t < 7. else 2 if 7.8 < t < 16. else 0; hit = lambda t: t > HIT + .05 and phase(t) == 2
    row(f, ["load"], [lambda t: ("none", "push of 20 N", "1 kg falls 25 cm")[phase(t)]], lambda t: 1, column=290)
    for i in (0, 1): row(f, [f"{RATIO[i]} : 1"], [lambda t, i=i: f"shock {SHOCK[i]:.0f} Nm" if hit(t) else number(degrees(angle(i, t)), "°") + (" (not backdrivable)" if i and phase(t) == 1 and press(t) > .5 else "")], lambda t, i=i: 2 if i and (hit(t) or phase(t) == 1 and press(t) > .5) else 1, column=290)
    def pose(t):
        for i, (x, C, arm, stamp, b) in enumerate(units):
            q = angle(i, t); arm.matrix_world = Matrix.Translation((x, 0, H)) @ Matrix.Rotation(q, 4, "Y"); tip = (x + 1.1 * cos(q) + .065 * sin(q), H - 1.1 * sin(q) + .065 * cos(q))
            up = 2.7 * (1 - ease((t - .6) / 1.8) + ease((t - 7.2) / 1.6)); stamp.matrix_world = Matrix.Translation((tip[0], 0, tip[1] + up + .004)); [setattr(o, "hide_render", up > 2.69) for o in stamp.children]
            z = height(i, t) * U; b.matrix_world = Matrix.Translation((x + 1.1, 0, H + .068 + z)); [setattr(o, "hide_render", t < 7.7 or t > 16.2) for o in b.children]
        q = -angle(0, t); x, C = units[0][0], units[0][1]; sun.matrix_world = C @ Matrix.Rotation(8 * q, 4, "Z")
        for k, o in enumerate(planets): a = tau * k / 3; o.matrix_world = C @ Matrix.Translation((d * cos(a + q), d * sin(a + q), 0)) @ Matrix.Rotation(a + pi + pi / p + q * (1 - r / p), 4, "Z")
    return pose
