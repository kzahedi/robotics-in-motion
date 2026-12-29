"""What the films about robot fingers share: finger parts, a ball, and where a finger part touches it. All in the plane y = 0; a finger lies along x and bends upwards."""
from math import cos, hypot, pi, sin
import numpy as np
from mathutils import Matrix, Vector

THICK = .105      # half the thickness of a finger part
def turn(p, a): return p[0] * cos(a) - p[1] * sin(a), p[0] * sin(a) + p[1] * cos(a)
def chain(angles, lengths, start=(0., 0.)):
    """The joints of a finger and the direction of each part: [(x, z, direction), ...] and the tip."""
    x, z = start; d = 0.; J = []
    for a, l in zip(angles, lengths): d += a; J.append((x, z, d)); x += l * cos(d); z += l * sin(d)
    return J, (x, z)
def gap(j, l, ball):
    """Free space between a finger part (joint with direction, length) and the ball (x, z, radius)."""
    dx, dz = ball[0] - j[0], ball[1] - j[1]; u = min(l, max(0., dx * cos(j[2]) + dz * sin(j[2]))); return hypot(dx - u * cos(j[2]), dz - u * sin(j[2])) - ball[2] - THICK
def touch(i, angles, lengths, ball, most):
    """How far joint i can bend until its part touches the ball."""
    def free(a): J, _ = chain([*angles[:i], a], lengths); return gap(J[i], lengths[i], ball) > 0
    A = np.linspace(0, most, 160); k = next((k for k, a in enumerate(A) if not free(a)), None)
    if k is None: return most
    if k == 0: return 0.
    lo, hi = A[k - 1], A[k]
    for _ in range(18): m = (lo + hi) / 2; lo, hi = (m, hi) if free(m) else (lo, m)
    return lo

def part(f, l, colour, width=.26, tip=False):
    """One finger part, its joint at the origin. A list of objects."""
    b = f.join(f.box((l, width, 2 * THICK), (l / 2, 0, 0)), f.cylinder(THICK, width, (0, 0, 0), "y"), f.cylinder(THICK, width, (l, 0, 0), "y")); P = []
    if not tip: b = f.cut(b, f.box((.30, width * .56, .5), (l, 0, 0)))      # a fork for the next part
    b = f.cut(b, *[f.box((.34, width * .30, .5), (0, s * width * .46, 0)) for s in (1, -1)]); P.append(f.done(b, colour, .012)); P.append(f.done(f.cylinder(.042, width + .06, (0, 0, 0), "y"), f.PIN, .006))
    if tip: P.append(f.done(f.box((l * .62, width * .9, .05), (l * .62, 0, THICK + .012)), f.material("rubber", (.03, .032, .04), 0, .7), .02))
    return P
def put(g, j, z0): g.matrix_world = Matrix.Translation((j[0], 0, z0 + j[1])) @ Matrix.Rotation(-j[2], 4, "Y")
def ball(f, b, z0):
    """The ball on a thin rod that goes up out of the picture."""
    o = f.done(f.ball(b[2], (b[0], 0, z0 + b[1])), f.material("ball", (.55, .57, .62), .1, .35), 0); r = f.done(f.cylinder(.014, 6, (b[0], 0, z0 + b[1] + b[2] + 2.98)), f.PIN, 0); return f.group(o, r)
