"""LIDAR: a turning laser distance sensor. Each distance with its angle gives one point; the points draw the room."""
from math import cos, degrees, pi, sin, tau
from mathutils import Matrix
from motion.light import BLUE, RED, YELLOW, Dots, Ray, ease, glow, hit, line

Z, N = .5, 240; AT = (-.35, -.1); X0, X1, Y0, Y1 = -1.9, 2.1, -1.5, 1.6; BOXES = ((.95, .75, .55, .7), (-1.25, .95, .5, .5), (1.2, -.75, .7, .4))      # x, y, width, depth
box = lambda x, y, w, d: [((x - w / 2, y - d / 2), (x + w / 2, y - d / 2)), ((x + w / 2, y - d / 2), (x + w / 2, y + d / 2)), ((x + w / 2, y + d / 2), (x - w / 2, y + d / 2)), ((x - w / 2, y + d / 2), (x - w / 2, y - d / 2))]
WALLS = box((X0 + X1) / 2, (Y0 + Y1) / 2, X1 - X0, Y1 - Y0) + [w for b in BOXES for w in box(*b)]
A = [tau * i / N - pi / 2 for i in range(N)]; WAYS = [hit(AT, (cos(a), sin(a)), WALLS)[0] for a in A]; P = [(AT[0] + cos(a) * (w - .03), AT[1] + sin(a) * (w - .03), Z) for a, w in zip(A, WAYS)]
T0, TURN = .8, 6.4
def build(f):
    from motion.light import scanner
    f.seconds = 12.; low = .16; f.done(f.box((X1 - X0 + .2, Y1 - Y0 + .2, .04), ((X0 + X1) / 2, (Y0 + Y1) / 2, .0)), f.LINE, .01); parts = []
    for sx, sy, x, y, h in ((X1 - X0 + .2, .1, (X0 + X1) / 2, Y1 + .05, .75), (.1, Y1 - Y0, X1 + .05, (Y0 + Y1) / 2, .75), (.1, Y1 - Y0, X0 - .05, (Y0 + Y1) / 2, low), (X1 - X0 + .2, .1, (X0 + X1) / 2, Y0 - .05, low)): f.done(f.box((sx, sy, h), (x, y, h / 2)), f.STILL, .012)
    for x, y, w, d in BOXES: parts.append(f.done(f.box((w, d, .62), (x, y, .31)), f.PIN, .02))
    head = scanner(f, (*AT, Z), .16); beam = Ray(f, glow(f, RED, 5)[0], .012); spot = Dots(f, 1, glow(f, RED, 6)[0], .055, 3); dots = Dots(f, N, glow(f, BLUE, 3)[0], .024)
    f.stage((.1, 0, .3), 1.31, high=52, side=-68); f.heading("LIDAR", "angle + distance = one point", "a laser turns, and its|points draw the room")
    turned = lambda t: tau * min(1., max(0., (t - T0) / TURN)); now = lambda t: min(N - 1, int(turned(t) / tau * N)); on = lambda t: int(T0 <= t < T0 + TURN)
    line(f, "angle", lambda t: f"{degrees(turned(t)):.0f}°", on); line(f, "d", lambda t: f"{WAYS[now(t)]:.2f} m" if on(t) else "...", on); line(f, "points", lambda t: f"{0 if t < T0 or t > 11.6 else now(t) + 1}", lambda t: int(T0 <= t < 11.6))
    def pose(t):
        a = turned(t) - pi / 2; head.matrix_world = Matrix.Translation((*AT, Z)) @ Matrix.Rotation(a, 4, "Z"); k = now(t); dots.put(P[:k + 1], (1 - ease((t - 11.2) / .6)) if t > T0 else 0)
        if on(t): beam.put((AT[0] + cos(a) * .16, AT[1] + sin(a) * .16, Z), P[k]); spot.put([P[k]])
        else: beam.hide(); spot.put([P[0]], 0)
        # the lid view: once all points are there, the boxes sink and only the map is left
        s = ease((t - 7.6) / 1.) * (1 - ease((t - 10.6) / .9))
        for o in parts: o.matrix_world = Matrix.Translation((o.location.x, o.location.y, .31 * (1 - s) + .012)) @ Matrix.Diagonal((1, 1, 1 - .96 * s, 1))
    return pose
