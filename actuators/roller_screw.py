"""Planetary roller screw: the motor turns a screw with five threads, thin rollers with threads run around it, and the nut slides. The load is spread over many threads, so a thin actuator pushes with great force, for example at the knee of a humanoid. But what arrives at the knee depends on its angle, because the lever gets shorter.
Calculated: threads, rollers and lever. 1 unit is 80 mm; screw 24 mm, rollers 8 mm, 5 mm per turn (drawn coarser); 4000 N."""
from math import cos, degrees, hypot, pi, radians, sin, tau
import bpy
import numpy as np
from mathutils import Matrix
from motion.light import ease
from motion.panel import number, row

END = 18.; P = .062; RS, RR = .15, .05; RN, RC = RS + 2 * RR, RS + RR; DEEP = .016; STARTS = 5; LEAD = STARTS * P; H = 1.62; KNEE = (1.55, H - .42); CRANK, REST = .52, radians(62); ROD = 1.02; FORCE = 4000.; METRE = 12.5      # drawn units per metre
def thread(f, r, starts, length, colour, inside=0., around=72, fine=10):
    """A threaded rod along x, or with inside > 0 a tube of that outer radius with a thread in it, open in front."""
    n = int(length / P * fine); a = np.linspace(0, tau, around, endpoint=False) if not inside else np.radians(np.linspace(-65, 170, around)); x = (np.arange(n + 1) / fine) * P - length / 2; u = (x[:, None] / P - starts * a[None] / tau) % 1.; q = r + (DEEP * (1 - 4 * np.abs(u - .5)) if not inside else -DEEP * (1 - 4 * np.abs((u + .5) % 1. - .5)))
    V = np.stack([np.broadcast_to(x[:, None], q.shape), q * np.cos(a), q * np.sin(a)], -1).reshape(-1, 3).tolist(); m = around; F = [(i * m + k, i * m + (k + 1) % m, (i + 1) * m + (k + 1) % m, (i + 1) * m + k) for i in range(n) for k in range(m if not inside else m - 1)]
    if inside:
        o = len(V); V += [(xx, inside * cos(b), inside * sin(b)) for xx in x for b in a]; F += [(o + i * m + k, o + (i + 1) * m + k, o + (i + 1) * m + k + 1, o + i * m + k + 1) for i in range(n) for k in range(m - 1)]
        for i in range(n):
            for k in (0, m - 1): F.append((i * m + k, (i + 1) * m + k, o + (i + 1) * m + k, o + i * m + k))
        for i in (0, n): F += [(i * m + k, i * m + k + 1, o + i * m + k + 1, o + i * m + k) for k in range(m - 1)]
    else: F += [tuple(range(m)), tuple(n * m + k for k in range(m))]
    M = bpy.data.meshes.new("thread"); M.from_pydata(V, [], F); M.validate(); o = bpy.data.objects.new("thread", M); f.scene.collection.objects.link(o); bpy.context.view_layer.objects.active = o; bpy.ops.object.select_all(action="DESELECT"); o.select_set(True); bpy.ops.object.mode_set(mode="EDIT"); bpy.ops.mesh.select_all(action="SELECT"); bpy.ops.mesh.normals_make_consistent(inside=False); bpy.ops.object.mode_set(mode="OBJECT"); return f.done(o, colour, 0)
joint = lambda a: (KNEE[0] + CRANK * cos(pi / 2 + REST - a), KNEE[1] + CRANK * sin(pi / 2 + REST - a))      # the end of the crank; a: how far the knee has turned
def nut(a): x, z = joint(a); return x - (ROD ** 2 - (z - H) ** 2) ** .5
def lever(a): x, z = joint(a); n = nut(a); dx, dz = x - n, z - H; l = hypot(dx, dz); return abs((x - KNEE[0]) * dz - (z - KNEE[1]) * dx) / l / METRE / (dx / l)      # metres; the rod pushes a little harder than the nut, because it stands at an angle
A = np.linspace(0, radians(100), 300); X = np.array([nut(a) for a in A]); WAY = X[-1] - X[0]
drive = lambda t: WAY * (ease((t - 1.) / 6.4) - ease((t - 10.2) / 6.6)); knee = lambda t: float(np.interp(drive(t) + X[0], X, A)); BEST = max(FORCE * lever(a) for a in A); print("blocked: torque", [round(FORCE * lever(a)) for a in A[::50]], "turns", round(WAY / LEAD, 1), "way", round(WAY, 2))

def build(f):
    f.seconds = END; dark = f.material("dark", (.03, .032, .04), .2, .45); x0 = X[0]
    f.done(f.box((3.9, 1.0, .1), (.05, 0, .05)), f.STILL, .03); f.done(f.box((.2, .42, H - .5), (-1.45, .1, (H - .5) / 2 + .08)), f.STILL, .02); f.done(f.box((3.25, .12, .16), (-.12, .33, H - .42)), f.STILL, .02)
    f.done(f.box((.5, .34, .10), (-1.52, .15, H - .40)), f.STILL, .01); f.done(f.cylinder(.33, .52, (-1.62, 0, H), "x", 128), dark, .03); f.done(f.cylinder(.20, .10, (-1.31, 0, H), "x"), f.PIN, .01); f.done(f.cylinder(.09, .62, (KNEE[0], .12, KNEE[1]), "y"), f.PIN, .008)
    long = x0 + WAY + .36 + 1.26; screw = f.group(thread(f, RS, STARTS, long, f.MOVES)); body = thread(f, RN, STARTS, .52, f.DRIVEN, .325); n = 8; rollers = [f.group(thread(f, RR, 1, .46, f.PIN, around=36), f.done(f.cylinder(.022, .54, axis="x"), f.PIN, .003)) for _ in range(n)]
    fork = f.done(f.join(f.box((.10, .10, .60), (.30, .30, 0)), f.box((.55, .06, .08), (.05, .345, 0))), f.DRIVEN, .008); slide = f.group(body, fork, *[f.done(f.cut(f.cylinder(.325, .035, (s * .275, 0, 0), "x", 128), f.cylinder(RS + DEEP + .012, .2, (s * .275, 0, 0), "x")), f.DRIVEN, .005) for s in (1,)], f.done(f.box((.07, .10, .16), (.30, -.29, 0)), f.DRIVEN, .008), f.done(f.cylinder(.035, .16, (.30, -.34, 0), "y"), f.PIN, .005))
    rod = f.group(*[f.done(f.join(f.box((ROD - .30, .05, .09), ((ROD + .30) / 2 - .0, y, 0)), f.cylinder(.07, .05, (ROD, y, 0), "y"), f.cylinder(.07, .05, (.30, y, 0), "y")), f.DRIVEN, .008) for y in (-.36,)])
    crank = f.group(f.done(f.join(f.box((.12, .07, CRANK), (0, -.27, CRANK / 2)), f.cylinder(.09, .07, (0, -.27, CRANK), "y"), f.cylinder(.15, .07, (0, -.27, 0), "y")), f.DRIVEN, .01), f.done(f.cylinder(.04, .24, (0, -.31, CRANK), "y"), f.PIN, .005)); shin = f.group(f.done(f.join(f.box((.20, .16, .98), (0, -.12, -.49)), f.cylinder(.17, .16, (0, -.12, 0), "y"), f.cylinder(.11, .16, (0, -.12, -.98), "y")), f.DRIVEN, .02))
    f.stage((.12, 0, 1.24), 1.40, high=14, side=-74, floor=3000); f.heading("Planetary|roller screw", "rotation becomes linear force", "threaded rollers share the load|over many contacts")
    torque = lambda t: FORCE * lever(knee(t)); weak = lambda t: torque(t) < .72 * BEST
    row(f, ["nut"], [lambda t: number(drive(t) * 80, " mm")], lambda t: 1, column=290); row(f, ["force"], [lambda t: "4000 N"], lambda t: 1, column=290); row(f, ["knee"], [lambda t: number(degrees(knee(t)), "°")], lambda t: 1, column=290); row(f, ["torque"], [lambda t: number(torque(t), " Nm") + (" (short lever arm)" if weak(t) else "")], lambda t: 2 if weak(t) else 1, column=290)
    def pose(t):
        s = drive(t); a = knee(t); x = x0 + s; al = -tau * s / LEAD; base = Matrix.Translation(((x0 + WAY + .36 - 1.26) / 2, 0, H)); screw.matrix_world = base @ Matrix.Rotation(al, 4, "X"); slide.matrix_world = Matrix.Translation((x, 0, H))
        for k, o in enumerate(rollers):
            c0 = tau * k / n; c = c0 + al * RS / (2 * RC); own = (c - c0) * (1 - RN / RR)
            z = x - (x0 + WAY + .36 - 1.26) / 2; ph = (z / P - STARTS * (c - al) / tau) + .5; psi = tau * ph - 0.; o.matrix_world = Matrix.Translation((x, RC * cos(c), H + RC * sin(c))) @ Matrix.Rotation(c + pi + psi, 4, "X")
        e = joint(a); rod.matrix_world = Matrix.Translation((x, 0, H)) @ Matrix.Rotation(-np.arctan2(e[1] - H, e[0] - x), 4, "Y"); rod.matrix_world = Matrix.Translation((e[0], 0, e[1])) @ Matrix.Rotation(-np.arctan2(e[1] - H, e[0] - x), 4, "Y") @ Matrix.Translation((-ROD, 0, 0))
        crank.matrix_world = Matrix.Translation((KNEE[0], 0, KNEE[1])) @ Matrix.Rotation(a - REST, 4, "Y"); shin.matrix_world = Matrix.Translation((KNEE[0], 0, KNEE[1])) @ Matrix.Rotation(radians(65) - a * .95 , 4, "Y")
    return pose
