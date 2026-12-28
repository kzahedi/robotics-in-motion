"""LIDAR: the echo of an earlier flash. This one sends every 200 nanoseconds, so everything farther than 30 metres looks 30 metres closer."""
from mathutils import Matrix, Vector
from motion.light import BLUE, PINK, RED, YELLOW, Dots, Ray, ease, glow, line, scanner

LIGHT = 299792458.; EVERY = 200e-9; FAR = LIGHT * EVERY / 2      # 30 m
M = .085; NEAR_D, FAR_D = 20., 40.; X0, Z = -1.85, .55; SLOW = 1.5; WAY = 2 * FAR * M / SLOW / 1.0      # 1 m in the film; one flash every 1.5... seconds of film
GAP = 2 * FAR * M / WAY; LONG = .3; T0 = (.6, 7.); END = (6.3, 14.4)
def build(f):
    f.seconds = 15.; x = lambda t: X0 + M * (NEAR_D + (FAR_D - NEAR_D) * ease((t - 6.2) / .7) * (1 - ease((t - 14.2) / .7)))
    head = scanner(f, (X0 - .2, 0, Z), .2); w = f.group(f.done(f.box((.35, 1.5, 1.2), (.175, 0, .6)), f.STILL, .02)); red, pink = glow(f, BLUE, 4)[0], glow(f, PINK, 4)[0]; R = [(Ray(f, m, .026), Ray(f, m, .026)) for m in (red, pink, red, pink, red)]
    for k in range(5): f.done(f.box((.012, .5 if k % 2 == 0 else .3, .01), (X0 + M * 10 * k, -.95, .01)), f.PIN, 0)
    f.stage((0, 0, .35), 1.3, high=30, side=-64); f.heading("Earlier|flash", "one flash every 200 ns", "from 30 m on, the echo comes|after the next flash has left")
    case = lambda t: 0 if t < 6.6 else 1; D = (NEAR_D, FAR_D); shows = (NEAR_D, FAR_D - FAR); first = lambda i: T0[i] + 2 * D[i] * M / WAY; known = lambda t: first(case(t)) <= t < END[case(t)] - .1 and not (6.2 < t < 7)
    line(f, "true", lambda t: f"{(x(t) - X0) / M:.0f} m", lambda t: 1); line(f, "d", lambda t: f"{shows[case(t)]:.0f} m" if known(t) else "...", lambda t: 0 if not known(t) else 1 + case(t))
    def pose(t):
        i = case(t); d = D[i] * M; w.matrix_world = Matrix.Translation((x(t), 0, 0)); a, b, c = Vector((X0, .05, Z)), Vector((X0 + d, 0, Z)), Vector((X0, -.05, Z))
        for k, (o, e) in enumerate(R):
            t1 = T0[i] + k * GAP; s = (t - t1) * WAY
            if 0 < s < 2 * d + LONG and t1 + 2 * d / WAY < END[i] and t < END[i]: o.piece((a, b), s - LONG, s); e.piece((b, c), s - LONG - d, s - d)
            else: o.hide(); e.hide()
    return pose
