"""Helical joint: a screw in a nut. Turning and sliding are coupled by the thread, so one number says it all."""
from math import cos, radians, sin, tau
import bpy
from mathutils import Matrix, Vector
PITCH = .2

def screw(f, r, depth, length, z0, around=128):
    """A rod with a right-handed thread: its radius follows a helix. As many layers per turn as points around, so that the points lie along the thread and its edges are smooth."""
    N, V, F = round(length / PITCH * around), [], []
    for i in range(N + 1):
        z = z0 + PITCH * i / around; end = max(0., min(1., (z - z0) / (PITCH * .6), (z0 + length - z) / (PITCH * .6)))
        for k in range(around): a = tau * k / around; w = (z / PITCH - a / tau) % 1.; q = r - depth + depth * end * min(1., max(0., 1.55 - abs(w - .5) * 5.2)); V.append((q * cos(a), q * sin(a), z))
    for i in range(N): F += [t for k in range(around) for a, b, c, d in [(i * around + k, i * around + (k + 1) % around, (i + 1) * around + (k + 1) % around, (i + 1) * around + k)] for t in ((a, b, c), (a, c, d))]
    F += [tuple(reversed(range(around))), tuple(N * around + k for k in range(around))]; m = bpy.data.meshes.new("screw"); m.from_pydata(V, [], F); o = bpy.data.objects.new("screw", m); f.scene.collection.objects.link(o); return f.done(o, f.MOVES, 0)

def build(f):
    f.seconds = 8; f.done(f.cylinder(.85, .16, (0, 0, .08)), f.STILL, .03); f.done(f.cut(f.cylinder(.62, 1.15, (0, 0, .73), corners=6), f.cylinder(.345, 2, (0, 0, 1.2)), f.box((1.2, 1.2, 1.6), (.6, -.6, .8))), f.STILL, .02)
    g = f.group(screw(f, .34, .075, 1.55, .72), f.done(f.cylinder(.235, .35, (0, 0, 2.38)), f.MOVES), f.done(f.cylinder(.42, .24, (0, 0, 2.62), corners=6), f.MOVES, .03), f.done(f.cylinder(.05, .02, (.27, 0, 2.745)), f.PIN, 0))
    f.arrow([Vector((.80 * cos(a), .80 * sin(a), 1.55 + .62 * k / 90)) for k, a in ((k, radians(-150 + 4.6 * k)) for k in range(91))]); f.stage((0, 0, 1.35), 1.1)
    f.heading("Helical|joint", "1 degree of freedom", "turns and slides,|coupled by the thread"); turns = lambda t: 1.25 * (1 - cos(tau * t / 8)); f.value("φ", "°", lambda t: -360 * turns(t), lambda t: 1); f.value("d", " mm", lambda t: -PITCH * 100 * turns(t), lambda t: 1)
    def pose(t): g.matrix_world = Matrix.Translation((0, 0, -PITCH * turns(t))) @ Matrix.Rotation(-tau * turns(t), 4, "Z")
    return pose
