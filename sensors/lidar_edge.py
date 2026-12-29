"""LIDAR at an edge: the beam is not infinitely thin. At the edge of a box one part hits the box, the rest the wall behind it, and the sensor mixes the two: the point hangs in the air between them. A filter throws away points that have no neighbours."""
from math import atan2, cos, hypot, pi, sin, tau
import numpy as np
from mathutils import Matrix, Vector
from motion.light import BLUE, ORANGE, RED, Dots, Ray, ease, glow, hit, scanner
from motion.panel import number, row

AT, Z = (-1.75, -.1), .6; WALL = 1.75; BOX = (.35, .1, .5, .8); WIDE = .075; N, K = 70, 25; T0, TURN = .7, 7.5; CLEAN = 9.8      # width of the beam (radians, much more than in reality); points in the scan; thin rays that make up one beam
S = [((WALL, -3.), (WALL, 3.)), ((BOX[0] - BOX[2] / 2, BOX[1] - BOX[3] / 2), (BOX[0] - BOX[2] / 2, BOX[1] + BOX[3] / 2)), ((BOX[0] - BOX[2] / 2, BOX[1] - BOX[3] / 2), (BOX[0] + BOX[2] / 2, BOX[1] - BOX[3] / 2)), ((BOX[0] - BOX[2] / 2, BOX[1] + BOX[3] / 2), (BOX[0] + BOX[2] / 2, BOX[1] + BOX[3] / 2))]
A = np.linspace(-.40, .44, N); way = lambda a: hit(AT, (cos(a), sin(a)), S)[0]
def beam(a): return np.array([way(a + WIDE * ((k + .5) / K - .5)) for k in range(K)])
D = np.array([beam(a).mean() for a in A]); PURE = np.array([np.ptp(beam(a)) < .35 for a in A]); P = np.stack([AT[0] + (D - .02) * np.cos(A), AT[1] + (D - .02) * np.sin(A), 0 * A + Z], 1)
def build(f):
    f.seconds = 14.; f.done(f.box((.1, 2.9, 1.1), (WALL + .05, 0, .55)), f.STILL, .015); f.done(f.box((BOX[2], BOX[3], .85), (BOX[0], BOX[1], .425)), f.PIN, .02); head = scanner(f, (*AT, Z), .18); fan = [Ray(f, glow(f, RED, 2.5, .5)[0], .009) for _ in range(9)]; good, bad = Dots(f, N, glow(f, BLUE, 3)[0], .032), Dots(f, N, glow(f, ORANGE, 4)[0], .042)
    f.stage((.05, 0, .3), 1.22, high=48, side=-112); f.heading("Points|in the air", "a beam is wider than a line", "at an edge it hits two things,|the sensor mixes them"); now = lambda t: min(N - 1, max(0, int((t - T0) / TURN * N))); on = lambda t: T0 <= t < T0 + TURN; gone = lambda t: ease((t - CLEAN) / .6); clear = lambda t: 1 - ease((t - 13.) / .6); m = lambda t: bool(PURE[now(t)])
    row(f, ("beam hits",), (lambda t: "..." if not on(t) else "both" if not m(t) else "box" if D[now(t)] < 2.6 else "wall",), lambda t: 0 if not on(t) else 1 if m(t) else 2, column=310); row(f, ("measured",), (lambda t: f"{D[now(t)]:.2f} m" if on(t) else "...",), lambda t: 0 if not on(t) else 1 if m(t) else 2, column=310)
    left = lambda t: int((~PURE[:now(t) + 1]).sum()) if t > T0 and gone(t) < .5 and clear(t) > .5 else 0; row(f, ("in the air",), (lambda t: f"{left(t)} points",), lambda t: 2 if left(t) else 1, column=310)
    def pose(t):
        i = now(t); a = A[i]; head.matrix_world = Matrix.Translation((*AT, Z)) @ Matrix.Rotation(a if t < 13.4 else a + (A[0] - a) * ease((t - 13.4) / .55), 4, "Z")
        for k, r in enumerate(fan):
            if on(t): b = a + WIDE * (k / 8 - .5); w = way(b); r.put((AT[0] + .18 * cos(a), AT[1] + .18 * sin(a), Z), (AT[0] + w * cos(b), AT[1] + w * sin(b), Z))
            else: r.hide()
        s = (np.arange(N) <= i) * (t > T0) * clear(t); good.put(P, s * PURE); bad.put(P, s * ~PURE * (1 - gone(t)))
    return pose
if __name__ == "__main__": print("mixed", (~PURE).sum(), D[~PURE])
