"""LIDAR and difficult surfaces: a white wall scatters light back; black swallows it; a mirror shows a place that is not there; glass lets it through."""
from math import cos, pi, sin
from mathutils import Matrix, Vector
from motion.light import BLUE, ORANGE, RED, YELLOW, Dots, Ray, bounce, ease, glass, glow, line, scanner

S, Z, X = (-1.7, 0.), .55, .35; LONG = 5.; SEND = .8; TILT = pi / 5      # the mirror is turned by 36 degrees
CASES = ("white wall", "black", "mirror", "glass"); BOX_D = 1.5      # behind the mirror's edge stands a box, seen in the mirror; behind the glass stands a wall
SHARE = {"white wall": .80, "black": .03}      # how much of the light a surface scatters
def way(kind):
    """The path of the beam as points."""
    a, b = Vector((*S, Z)), Vector((X, 0, Z))
    if kind == "mirror": n = (-cos(TILT), -sin(TILT)); d = (1., 0.); k = 2 * (d[0] * n[0] + d[1] * n[1]); r = Vector((d[0] - k * n[0], d[1] - k * n[1], 0)); return [a, b, b + r * BOX_D]
    if kind == "glass": return [a, b, Vector((X + 1.25, 0, Z))]
    return [a, b]
def build(f):
    f.seconds = LONG * 4; scanner(f, (*S, Z), .19); case = lambda t: min(3, int(t / LONG)); W = way("mirror")
    white, black, mirror, clear = f.material("white", (.8, .8, .78), 0, .8), f.material("black", (.004, .004, .005), 0, .5), f.material("mirror", (.9, .92, .95), 1., .02), glass(f); G = []
    for m in (white, black, mirror, clear):
        g = f.group(f.done(f.box((.1, 1.5, 1.15), (.05, 0, .575)), m, .01), f.done(f.box((.4, 1.5, .05), (.05, 0, .025)), f.STILL, .012)); G.append(g)
    target = f.group(f.done(f.box((.5, .5, .9), (0, 0, .45)), white, .02)); behind = f.group(f.done(f.box((.1, 1.5, 1.15), (.05, 0, .575)), white, .01)); r = (W[2] - W[1]).normalized(); tp = W[2] + r * .25
    out, out2, back = Ray(f, glow(f, RED, 5)[0], .018), Ray(f, glow(f, RED, 5)[0], .018), Ray(f, glow(f, YELLOW, 3, .5)[0], .03); good, wrong = Dots(f, 1, glow(f, BLUE, 5)[0], .09, 3), Dots(f, 1, glow(f, ORANGE, 5)[0], .09, 3); ghost = Ray(f, glow(f, ORANGE, 2, .5)[0], .008)
    f.stage((.05, 0, .35), 1.32, high=34, side=-108); f.heading("LIDAR:|surfaces", "no light back, no distance", "black swallows it, mirrors and|glass send it somewhere else")
    total = lambda i: sum((q - p).length for p, q in zip(way(CASES[i]), way(CASES[i])[1:])); true = (X - S[0])
    u = lambda t: t - case(t) * LONG; known = lambda t: 2.2 <= u(t) < 4.4
    line(f, "surface", lambda t: CASES[case(t)], lambda t: 1, 300); line(f, "true", lambda t: f"{true:.2f} m", lambda t: 1, 300)
    line(f, "d", lambda t: "..." if not known(t) else "no echo" if case(t) == 1 else f"{total(case(t)):.2f} m", lambda t: 0 if not known(t) else 1 if case(t) == 0 else 2, 300)
    def pose(t):
        i, v = case(t), u(t); up = lambda k: (1 if k == i else 0) if .3 <= v <= 4.6 else ease(v / .3) if v < .3 and k == i else 1 - ease((v - 4.6) / .4) if v > 4.6 and k == i else 0
        for k, g in enumerate(G): s = up(k); g.matrix_world = Matrix.Translation((X, 0, 0)) @ Matrix.Rotation(TILT if k == 2 else 0, 4, "Z") @ Matrix.Diagonal((1, 1, max(s, 1e-4), 1)); [setattr(o, "hide_render", s < .01) for o in g.children]
        for g, k, at in ((target, 2, (tp.x, tp.y, 0)), (behind, 3, (X + 1.25, 0, 0))): s = up(k); g.matrix_world = Matrix.Translation(at) @ Matrix.Diagonal((1, 1, max(s, 1e-4), 1)); [setattr(o, "hide_render", s < .01) for o in g.children]
        P = way(CASES[i]); on = SEND < v < 4.4; L = total(i); s = (v - SEND) * 3.6; [q.hide() for q in (out, out2, back, ghost)]
        if on:
            out.piece((P[0], P[1]), 0, s)
            if len(P) > 2: out2.piece((P[1], P[2]), 0, s - (P[1] - P[0]).length)
        ok = on and known(t); at = Vector((S[0] + L, 0, Z)); good.put([P[-1]], float(ok and i == 0)); wrong.put([at], float(ok and i >= 2))
        if ok and i == 2: ghost.put(P[1], at)
    return pose
