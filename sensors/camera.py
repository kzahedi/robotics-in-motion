"""Camera: light from every point goes in a straight line through one small hole and lands upside down on the picture: u = f X / Z."""
from math import cos, pi, radians, sin
from mathutils import Matrix, Vector
from motion.light import BLUE, GREEN, ORANGE, PINK, RED, YELLOW, WHITE, Dots, Ray, ease, glass, glow, line

H = Vector((-.62, 0, 1.)); F = .95; A = .42      # the hole, the distance to the picture, half the edge of the cube. One unit in the film is one metre in front, one centimetre behind the hole
EDGES = [(i, j) for i in range(8) for j in range(i) if bin(i ^ j).count("1") == 1]
def build(f):
    f.seconds = 12.; far = lambda t: 2.35 - .95 * ease((t - 2.2) / 2.4) + .95 * ease((t - 7.4) / 2.4); spin = lambda t: .5 + .45 * sin(2 * pi * t / 12.)
    plate = f.cut(f.box((.05, 1.5, 1.5), H), f.cylinder(.03, .3, H, "x")); f.done(plate, glass(f, (.5, .75, .9), .16), 0); f.done(f.cut(f.cylinder(.07, .06, H, 'x'), f.cylinder(.03, .3, H, 'x')), f.MOVES, 0); screen = f.done(f.box((.04, 1.3, 1.3), H - Vector((F + .02, 0, 0))), f.material("screen", (.85, .86, .88), 0, .7), .008)
    for q in (0, -F - .02): f.done(f.box((.3, .9, .05), (H.x + q, 0, .025)), f.STILL, .012); f.done(f.box((.05, .12, .3), (H.x + q, 0, .13)), f.STILL, .008)
    colours = (RED, GREEN, BLUE, YELLOW, PINK, ORANGE, WHITE, (.4, .3, 1.)); mat = [glow(f, c, 2.5)[0] for c in colours]; ghost = [glow(f, c, 1.4, .45)[0] for c in colours]
    ball, spot, rays = [Dots(f, 1, m, .05, 3) for m in mat], [Dots(f, 1, m, .034, 2) for m in mat], [Ray(f, m, .006) for m in ghost]; edge = [Ray(f, f.PIN, .014) for _ in EDGES]; image = [Ray(f, f.LINE, .012) for _ in EDGES]
    f.stage((.12, 0, .85), 1.24, high=20, side=-50); f.heading("Camera", "u = f · X / Z", "straight lines through one hole:|near things look large"); size = lambda t: F * 2 * A / (far(t))
    line(f, "Z", lambda t: f"{far(t):.2f} m", lambda t: 1, 200); line(f, "picture", lambda t: f"{size(t) * 10:.1f} mm", lambda t: 1, 280)
    def pose(t):
        a = spin(t); c = H + Vector((far(t), 0, 0)); P = [c + Matrix.Rotation(a, 3, "Z") @ Vector([A * (1 if i >> k & 1 else -1) for k in range(3)]) for i in range(8)]
        Q = [H - (p - H) * (F / (p.x - H.x)) for p in P]; Q = [Vector((q.x + .004, q.y, q.z)) for q in Q]
        for i in range(8): ball[i].put([P[i]]); spot[i].put([Q[i]]); rays[i].put(P[i], Q[i])
        for (i, j), e, m in zip(EDGES, edge, image): e.put(P[i], P[j]); m.put(Q[i], Q[j])
    return pose
