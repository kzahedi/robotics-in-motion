"""Forward kinematics: from the joint angles to the place of the hand. A planar arm with three links (300, 250 and 150 mm) at 30, 40 and -20 degrees, first with sine and cosine, then with 4 x 4 matrices; an arm with six joints and Denavit-Hartenberg parameters; the workspace; and what one degree of error does.
All numbers in the picture are calculated here. The times come from the spoken text in youtube/algorithms.json."""
import json, os
from math import cos, degrees, hypot, pi, radians, sin
import numpy as np
from mathutils import Matrix, Vector
from motion.equation import BLUE, GREY, WHITE, Sheet, curtain, entry, minus, num
from motion.light import Ray, Wire, ease, glow
from motion.panel import Picture, label

TEXT = next(x for x in json.load(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "youtube/algorithms.json"))) if "forward_kinematics" in x["film"])
END = TEXT["seconds"]; AT = dict(zip(TEXT["beats"], TEXT["at"])); NEXT = dict(zip(TEXT["beats"], [*TEXT["at"][1:], END]))
L, Q = (300., 250., 150.), tuple(map(radians, (30, 40, -20)))
ORANGE, YELLOW, GREEN, RED = (1., .27, .05), (1., .66, .08), (.12, .85, .50), (1., .10, .08); COLOUR = (ORANGE, YELLOW, GREEN)
def dh(theta, d, a, alpha):
    """Denavit-Hartenberg: turn by theta about z, move by d along z, move by a along the new x, turn by alpha about it."""
    c, s, ca, sa = cos(theta), sin(theta), cos(alpha), sin(alpha); return np.array([[c, -s * ca, s * sa, a * c], [s, c * ca, -c * sa, a * s], [0, sa, ca, d], [0, 0, 0, 1]])
def frames(q, table=None):
    """The frame of every link, seen from the base."""
    T = [np.eye(4)]
    for i, a in enumerate(q): T.append(T[-1] @ (dh(a, 0, L[i], 0) if table is None else dh(a, *table[i]))); 
    return T
A = [dh(q, 0, l, 0) for q, l in zip(Q, L)]; T = frames(Q); HAND = T[3][:2, 3]; SUM = np.cumsum(Q)
SIX = [(400, 0, pi / 2), (0, 350, 0), (0, 300, 0), (110, 0, pi / 2), (110, 0, -pi / 2), (90, 0, 0)]; Q6 = tuple(map(radians, (30, 50, -70, 70, 60, 0)))      # d, a, alpha
WAY = [float(np.hypot(*(HAND - T[i][:2, 3]))) for i in range(3)]; OFF = [w * radians(1) for w in WAY]
TRUE = frames((Q[0] + radians(1), Q[1], Q[2]))[3][:2, 3]
assert np.allclose(HAND, (sum(l * cos(a) for l, a in zip(L, SUM)), sum(l * sin(a) for l, a in zip(L, SUM))))
K, K6, H = .0036, .0027, .95      # how long a millimetre is drawn, and how high the base is
LIMIT = ((0, 120), (-120, 120), (-90, 90)); r = np.random.default_rng(3); CLOUD = np.array([frames(np.radians([r.uniform(*l) for l in LIMIT]))[3][:2, 3] for _ in range(5000)])
HIGH, WIDE, NEAR = 12, 1.06, Vector((.52, 0, 1.55)); EYE = NEAR + Vector((0, -cos(radians(HIGH)), sin(radians(HIGH)))) * 10.2 * WIDE
def P(x, y, front=0.): p = Vector((x * K, 0, H + y * K)); return tuple(p + (EYE - p) * (front / -EYE.y))      # in front of the arm (or behind it), but on the line of sight, so that it covers the right place

def words(f):
    s = Sheet(f); a, n = AT, NEXT; X, dim = 96, GREY
    def chapter(k, name, first, last): s.line(X, 118, [(f"{k}  ", BLUE), (name, WHITE)], a[first], n[last] - .1, 50, True)
    th = lambda i: "θ" + "₁₂₃₄₅₆"[i]; el = lambda i: "l" + "₁₂₃"[i]; deg = lambda v: minus(f"{v:.0f}°")
    # the problem
    for i, l in enumerate(("Forward", "kinematics")): s.line(X, 330 + 128 * i, [(l, WHITE)], 0., n["lengths"] - .1, 112, True)
    s.line(X, 540, [("from joint angles to the hand", BLUE)], 0., n["lengths"] - .1, 40, True)
    for i in range(3): s.line(X, 650 + 62 * i, [(th(i) + " = ", COLOUR[i]), (deg(degrees(Q[i])), WHITE)], 3.2 + .8 * i, n["lengths"] - .1, 42); s.line(420, 650 + 62 * i, [(el(i) + " = ", COLOUR[i]), (f"{L[i]:.0f} mm", WHITE)], a["lengths"] + 1.8 + 1.2 * i, n["lengths"] - .1, 42)
    s.line(X, 860, [("hand:  x = ?   y = ?", BLUE)], 7.6, n["lengths"] - .1, 42)
    # one link
    chapter(1, "One link", "one", "circle"); q = one_angle; e = n["circle"] - .1; b = a["one"]
    for y, fn, w, g in ((250, "cos", "x", cos), (600, "sin", "y", sin)):
        k = b + (5.6 if g is cos else 8.2); m = a["one_numbers"] + (.8 if g is cos else 6.2)
        s.line(X, y, [(f"{w} = ", BLUE), (el(0), ORANGE), (f" · {fn} ", WHITE), (th(0), ORANGE)], k, e, 44)
        s.line(X, y + 70, [("   = ", dim), ("300", ORANGE), (f" · {fn} ", WHITE), (lambda t: deg(degrees(q(t))), ORANGE, "100°")], m, e, 44)
        s.line(X, y + 140, [("   = ", dim), ("300", ORANGE), (" · ", WHITE), (lambda t, g=g: num(g(q(t)), 3), WHITE, "−0.000")], m + 1., e, 44)
        s.line(X, y + 210, [("   = ", dim), (lambda t, g=g: num(300 * g(q(t))) + " mm", BLUE, "−000.0 mm")], m + 2.6, e, 44)
    # three links
    chapter(2, "Three links: add them up", "chain", "sum_y"); e = n["sum_y"] - .1; b = a["chain"]
    s.line(X, 205, [("direction of each link", dim)], b + .6, e, 30); b2 = a["chain_numbers"]
    for i, (w, l, k, m) in enumerate((("θ₁", "30°", .8, 1.6), ("θ₁ + θ₂", "30° + 40° = 70°", 4.8, 4.), ("θ₁ + θ₂ + θ₃", "70° − 20° = 50°", 8., 7.))): s.line(X, 258 + 52 * i, [("link " + str(i + 1) + ":  ", COLOUR[i]), (w, COLOUR[i])], b + k, e, 36); s.line(520, 258 + 52 * i, [("=  ", dim), (l, WHITE)], b2 + m, e, 36)
    for y, w, fn, g, beat, first in ((475, "x", "cos", cos, "sum_x", 1.), (785, "y", "sin", sin, "sum_y", 7.6)):
        b = a[beat]; V = [l * g(z) for l, z in zip(L, SUM)]; pieces = [(f"{w} = ", BLUE)]; numbers = [("   = ", dim)]
        for i in range(3): D = ("30°", "70°", "50°")[i]; pieces += [(el(i), COLOUR[i]), (f" {fn} ", WHITE), (("θ₁", "(θ₁+θ₂)", "(θ₁+θ₂+θ₃)")[i], COLOUR[i])] + [(" + ", dim)] * (i < 2); numbers += [(f"{L[i]:.0f}", COLOUR[i]), (f" {fn} ", WHITE), (D, COLOUR[i])] + [(" + ", dim)] * (i < 2)
        s.line(X, y, pieces, a["sum"] + first, e, 40); s.line(X, y + 62, numbers, b + .2, e, 40); z = s.line(X, y + 124, [("   = ", dim)], b + .9, e, 40)
        for i in range(3): z = s.line(z, y + 124, [(f"{L[i]:.0f}", COLOUR[i]), (" · ", WHITE), (num(g(SUM[i]), 3), WHITE)] + [(" + ", dim)] * (i < 2), b + .9, e, 40)
        z = s.line(X, y + 186, [("   = ", dim)], b + 1.4, e, 40)
        for i in range(3): z = s.line(z, y + 186, [(num(V[i]), COLOUR[i])] + [(" + ", dim)] * (i < 2), b + 1.4 + 1.9 * i, e, 40)
        s.line(z, y + 186, [("  =  ", dim), (num(sum(V)) + " mm", BLUE)], b + 7.4, e, 40)
    # matrices
    chapter(3, "A matrix for each link", "frames", "matrix_numbers"); e = n["matrix_numbers"] - .1; b = a["matrix"]; two = lambda i, j: WHITE if i < 3 and j < 3 else BLUE if i < 3 else GREY
    s.line(X, 196, [("homogeneous transformation (4 × 4)", dim)], a["frames"] + 7., e, 32); z = s.line(X, 345, [("Aᵢ = ", WHITE)], a["frames"] + 7., e, 38)
    s.matrix(z, 275, [["cos θᵢ", "−sin θᵢ", "0", "lᵢ cos θᵢ"], ["sin θᵢ", "cos θᵢ", "0", "lᵢ sin θᵢ"], ["0", "0", "1", "0"], ["0", "0", "0", "1"]], two, a["frames"] + 7., e, 34)
    for i, (w, l, c, k) in enumerate((("rotation", "upper left, 3 × 3", WHITE, 2.4), ("position", "last column", BLUE, 4.6), ("0  0  0  1", "last row, never changes", GREY, 6.6))): s.line(X, 560 + 50 * i, [(w, c)], b + k, e, 32); s.line(330, 560 + 50 * i, [(l, dim)], b + k, e, 32)
    b = a["matrix_numbers"]; z = s.line(X, 845, [("A₁ = ", ORANGE)], b, e, 38); s.matrix(z, 775, show(A[0]), two, b, e, 34); s.line(X, 1012, [("θ₁ = 30°,  l₁ = 300 mm", ORANGE)], b, e, 32)
    # multiply
    chapter(4, "Link after link: multiply", "multiply", "hand"); b, e = a["multiply"], a["hand"] - .1; c0, c1 = a["rule"], a["entry"]; lit = lambda t: ease((t - c0 - 5.) / .6)
    inrow = lambda i, j: (lambda t: tuple(np.array(ORANGE) * (1 - .72 * lit(t) * (i != 0)))); incol = lambda i, j: (lambda t: tuple(np.array(YELLOW) * (1 - .72 * lit(t) * (j != 3))))
    letters = lambda i: [[f"cos θ{i}", f"−sin θ{i}", "0", f"l{i} cos θ{i}"], [f"sin θ{i}", f"cos θ{i}", "0", f"l{i} sin θ{i}"], ["0", "0", "1", "0"], ["0", "0", "0", "1"]]
    s.line(X, 196, [("A₁", ORANGE), (" · ", WHITE), ("A₂", YELLOW), (" = ", WHITE), ("T₂", BLUE), ("     frame 2, seen from the base", dim)], b, e, 34)
    for U1, U2, t0, t1 in ((letters("₁"), letters("₂"), b + .6, c1 - .1), (show(A[0]), show(A[1]), c1 + .1, e)): z = s.matrix(X, 270, U1, inrow, t0, t1, 32); z = s.line(z + 12, 335, [("·", WHITE)], t0, t1, 38); s.matrix(z + 12, 270, U2, incol, t0, t1, 32)
    z = s.line(X, 575, [("T₂ = ", BLUE)], b + 4., e, 36); two_rows = show(T[2]); s.matrix(z, 500, two_rows, BLUE, b + 4., e, 33, lambda i, j: c1 + (16.6 if (i, j) == (0, 3) else 17.6)); s.word(z + 316, 500, "x", 33, BLUE, c0 + 5.6, c1 + 16.3)
    s.line(X, 756, [("row 1", ORANGE), (" times ", WHITE), ("column 4", YELLOW), (":", WHITE)], c0 + 4.6, e, 32)
    for i in range(4):
        u, v = A[0][0, i], A[1][i, 3]; y = 808 + 44 * i; k = c0 + (8.4, 9.6, 10.6, 11.4)[i]; m = c1 + (1.6, 6.2, 10.2, 11.6)[i]; s.line(X, y, [(letters("₁")[0][i], ORANGE), (" · ", WHITE), (letters("₂")[i][3], YELLOW)], k, e, 32)
        s.line(470, y, [("= ", dim), (entry(u, i), ORANGE), (" · ", WHITE), (entry(v, 3), YELLOW)], m, e, 32); s.line(790, y, [("= ", dim), (num(u * v, 2 if i != 2 else 0), WHITE)], m + 1.2, e, 32)
    s.line(X, 1002, [("x = ", BLUE), ("l₁ cos θ₁", ORANGE), (" + ", dim), ("l₂ cos (θ₁+θ₂)", YELLOW)], c0 + 14., e, 34); s.line(590, 1002, [("= ", dim), (num(T[2][0, 3], 2) + " ≈ " + num(T[2][0, 3]) + " mm", BLUE)], c1 + 15.4, e, 34)
    b, e = a["hand"], n["hand"] - .1; s.line(X, 196, [("T₂", BLUE), (" · ", WHITE), ("A₃", GREEN), (" = ", WHITE), ("T₃", BLUE), ("     the hand, seen from the base", dim)], b, e, 34)
    z = s.matrix(X, 270, two_rows, BLUE, b + 1., e, 33); z = s.line(z + 14, 335, [("·", WHITE)], b + 1., e, 40); s.matrix(z + 14, 270, show(A[2]), GREEN, b + 1., e, 33)
    z = s.line(X, 625, [("T₃ = ", BLUE)], b + 2.6, e, 38); s.matrix(z, 545, show(T[3]), two, b + 2.6, e, 38)
    s.line(X, 840, [("position:  ", dim), (f"x = {num(HAND[0])} mm,  y = {num(HAND[1])} mm", BLUE)], b + 4.6, e, 34); s.line(X, 896, [("direction:  ", dim), ("cos θ = 0.643,  sin θ = 0.766,  so θ = 50°", WHITE)], b + 11.4, e, 34)
    # order
    chapter(5, "The order matters", "order", "order_numbers"); b, e = a["order"], n["order_numbers"] - .1; b2 = a["order_numbers"]; R, M = dh(Q[0], 0, 0, 0), dh(0, 0, 300, 0); low = [["0", "0", "1", "0"], ["0", "0", "0", "1"]]
    for y, l, c, k, W, name, (u, v), k2 in ((210, "first turn, then move", ORANGE, 9.3, R @ M, "R · M = ", ("l cos θ", "l sin θ"), 1.2), (590, "first move, then turn", GREEN, 12.4, M @ R, "M · R = ", ("l", "0"), 7.4)):
        s.line(X, y, [(l, c)], b + k, e, 36); z = s.line(X, y + 150, [(name, c)], b + k + .5, e, 34); z = s.matrix(z, y + 76, [["cos θ", "−sin θ", "0", u], ["sin θ", "cos θ", "0", v]] + low, two, b + k + .5, e, 30); z = s.line(z + 12, y + 150, [("= ", WHITE)], b2 + k2, e, 34); s.matrix(z, y + 76, show(W), two, b2 + k2, e, 30)
    s.line(X, 970, [("R: rotation by θ = 30°,   M: movement by l = 300 mm along x", dim)], b + 1.6, e, 30); s.line(X, 1018, [("from left to right, every step along the axes of the moving frame", WHITE)], b + 5.2, e, 30)
    # six joints
    chapter(6, "Six joints in space", "dh", "six"); b, e = a["dh"], n["six"] - .1; s.line(X, 190, [("Denavit-Hartenberg parameters", dim)], b + 5., e, 32); col = (X, 230, 400, 560, 730)
    for x, w, k in zip(col, ("joint", "θ", "d  (mm)", "a  (mm)", "α"), (5., 11.3, 12.9, 14.2, 15.3)):
        s.line(x, 250, [(w, BLUE)], b + k, e, 32)
        for i in range(6): hot = (lambda t: YELLOW if AT["dh_matrix"] < t < NEXT["dh_matrix"] else WHITE) if i == 1 else WHITE; s.line(x, 300 + 44 * i, [(str(i + 1) if w == "joint" else (lambda t, i=i: deg(degrees(six(t)[i]))) if w == "θ" else f"{SIX[i][0]}" if w[0] == "d" else f"{SIX[i][1]}" if w[0] == "a" else deg(degrees(SIX[i][2])), hot, *(["−000°"] if w == "θ" else []))], b + k, e, 31)
    b, e2 = a["dh_matrix"], n["dh_matrix"] - .1; z = s.line(X, 676, [("Aᵢ = ", WHITE)], b, e2, 32); s.matrix(z, 610, [["cos θ", "−sin θ cos α", "sin θ sin α", "a cos θ"], ["sin θ", "cos θ cos α", "−cos θ sin α", "a sin θ"], ["0", "sin α", "cos α", "d"], ["0", "0", "0", "1"]], two, b, e2, 27)
    z = s.line(X, 900, [("A₂ = ", YELLOW)], b + 2.8, e2, 32); s.matrix(z, 838, show(dh(Q6[1], *SIX[1])), two, b + 2.8, e2, 27)
    b = a["six"]; s.line(X, 640, [("T₆ = A₁ · A₂ · A₃ · A₄ · A₅ · A₆", WHITE)], b, e, 36); z = s.line(X, 790, [("   = ", dim)], b + .8, e, 36)
    s.matrix(z, 715, [[(lambda t, i=i, j=j: entry(frames(six(t), SIX)[6][i, j], j)) for j in range(4)] for i in range(4)], two, b + .8, e, 34); s.line(X, 960, [("orientation", WHITE), ("  and  ", dim), ("position", BLUE), ("  of the hand", dim)], b + 2.6, e, 32)
    # workspace
    chapter(7, "Workspace", "workspace", "workspace"); b, e = a["workspace"], n["workspace"] - .1; s.line(X, 200, [("random angles within the joint limits", dim)], b + 2., e, 32)
    for i, (lo, hi) in enumerate(LIMIT): s.line(X, 270 + 54 * i, [(th(i), COLOUR[i]), (minus(f":  {lo}° to {hi}°"), WHITE)], b + 2. + .3 * i, e, 36)
    s.line(X, 470, [(lambda t: f"{count(t)}", BLUE, "5000"), ("  places of the hand", WHITE)], b + 3.4, e, 40); s.line(X, 530, [("reachable workspace", BLUE)], b + 9., e, 36)
    # error
    chapter(8, "When an angle is wrong", "error", "calibrate"); b, e, b2 = a["error"], n["error_numbers"] - .1, a["error_numbers"]; s.line(X, 215, [("error at the hand  ≈  ", dim), ("r", WHITE), (" · ", WHITE), ("Δθ", RED)], b + 4.8, e, 42); s.line(X, 268, [("r: distance from the joint to the hand,   Δθ: in radians", dim)], b + 9., e, 30); s.line(X, 330, [("Δθ = 1° = π / 180 = 0.01745", RED)], b2 + .4, e, 34)
    for i in range(3): m = b2 + (1.8, 7.4, 10.)[i]; s.line(X, 420 + 112 * i, [(f"joint {i + 1}", COLOUR[i]), (" wrong by 1°", WHITE)], m, e, 34); s.line(X, 472 + 112 * i, [(num(WAY[i]) + " mm", COLOUR[i]), (" · 0.01745 = ", WHITE), (num(OFF[i]) + " mm", RED)], m + 1., e, 38)
    s.line(X, 780, [("in the picture the error is drawn 10 times larger", dim)], b + 3., n["calibrate"] - .1, 30)
    b, e = a["calibrate"], n["calibrate"] - .1; s.line(X, 215, [("encoder says ", dim), ("θ₁ = 30°", ORANGE)], b + .3, e, 34); s.line(X, 268, [("calculated:  ", dim), (f"x = {num(HAND[0])},  y = {num(HAND[1])}", BLUE)], b + .6, e, 34)
    s.line(X, 370, [("measured from outside:  ", dim), (f"x = {num(TRUE[0])},  y = {num(TRUE[1])}", RED)], b + 4.6, e, 34); s.line(X, 472, [("calibration:  ", dim), ("θ₁ = encoder + 1° = 31°", ORANGE)], b + 6.6, e, 34); s.line(X, 525, [("calculated:  ", dim), (f"x = {num(TRUE[0])},  y = {num(TRUE[1])}", BLUE)], b + 7.4, e, 34)
    # next
    b, e = a["next"], END - .3; s.line(X, 118, [("The other way round", WHITE)], b, e, 50, True); s.line(X, 230, [("forward:  ", dim), ("angles", ORANGE), ("  →  ", WHITE), ("hand", BLUE)], b + .5, e, 40); s.line(X, 280, [("serial chain: always exactly one answer", dim)], b + 5.4, e, 32)
    s.line(X, 390, [("inverse:  ", dim), ("hand", BLUE), ("  →  ", WHITE), ("angles", ORANGE)], b + 8.9, e, 40); s.line(X, 440, [(f"x = {num(HAND[0])} mm,  y = {num(HAND[1])} mm", BLUE)], b + 10.6, e, 34)
    for i in range(3): s.line(X + 200 * i, 510, [(th(i) + " = ?", COLOUR[i])], b + 12.1, e, 40)

show = lambda M: [[entry(v, j) for j, v in enumerate(r)] for r in M]
ERR = [AT["error"] + 4.6, AT["error_numbers"] + 7.2, AT["error_numbers"] + 9.8]
def one_angle(t): u = t - AT["circle"]; return Q[0] + radians(75) * (ease((u - .3) / 2.2) - ease((u - 2.9) / 2.2))
def six(t):
    u = ease((t - AT["six"] - 2.6) / 1.) * ease((NEXT["six"] - 1.2 - t) / 1.2); w = t - AT["six"]; return tuple(q + radians(k) * u * sin(w * v) for q, k, v in zip(Q6, (30, 14, 16, 25, 30, 60), (.9, 1.1, 1.3, 1.5, 1.2, 1.7)))
def count(t): return int(5000 * ease((t - AT["workspace"] - 2.6) / 6.))

def triad(f, size, flat=True):
    """The axes of a frame: x red, y green, z blue."""
    P = []
    for i, c in enumerate((RED, (.15, .9, .25), (.15, .45, 1.))[:2 if flat else 3]):
        m, _ = glow(f, c, 1.6); d = Vector((i == 0, 0, i == 1)) if flat else Vector((i == 0, i == 1, i == 2)); R = d.to_track_quat("Z", "Y").to_matrix().to_4x4(); a = f.done(f.cylinder(size * .035, size * .8, corners=20), m, 0); a.matrix_world = R @ Matrix.Translation((0, 0, size * .4))
        import bpy; bpy.ops.mesh.primitive_cone_add(radius1=size * .09, depth=size * .24, vertices=32); h = f.done(bpy.context.object, m, 0); h.matrix_world = R @ Matrix.Translation((0, 0, size * .9)); P += [a, h]
    for o in P: o.visible_shadow = False
    return f.group(*P)
def flat(x, y, a, front=0.): return Matrix.Translation(P(x, y, front)) @ Matrix.Rotation(-a, 4, "Y")
def visible(g, on):
    for o in g.children: o.hide_render = not on

def build(f):
    f.seconds = END; a, n = AT, NEXT; f.stage(NEAR, WIDE, high=HIGH, side=-90, floor=3000); near = NEAR; ground = f.FLOOR.node_tree.nodes["Principled BSDF"].inputs; ground["Roughness"].default_value = .9; ground["Specular IOR Level"].default_value = .05; words(f); close = curtain(f)
    def look(centre, wide, high, side): c = Vector(centre); g, h = radians(side), radians(high); at = c + Vector((cos(g) * cos(h), sin(g) * cos(h), sin(h))) * 10.2 * wide; f.camera.matrix_world = Matrix.Translation(at) @ (c - at).to_track_quat("-Z", "Y").to_matrix().to_4x4()
    # planar arm: three links, each with its own see-through value
    def links(alpha, ghost=False):
        G = []
        for i, l in enumerate(L):
            pin = f.PIN.copy(); m = f.material("link", COLOUR[i] if ghost else ((.90, .20, .02), (.93, .50, .04), (.03, .50, .26))[i], .2, .32, .4 if ghost else 0.); l *= K; b = f.join(f.box((l - (.10 if i == 2 else 0), .09, .13), ((l - (.10 if i == 2 else 0)) / 2, 0, 0)), f.cylinder(.105, .09, (0, 0, 0), "y"), *([] if i == 2 else [f.cylinder(.085, .09, (l, 0, 0), "y")])); parts = [f.done(b, m, .012), f.done(f.cylinder(.045, .13, (0, 0, 0), "y"), m if ghost else pin, .005)]
            if i == 2: parts += [f.done(f.box((.14, .07, .03), (l - .05, 0, s * .055)), m if ghost else pin, .006) for s in (1, -1)]
            G.append((f.group(*parts), [w.node_tree.nodes["Principled BSDF"].inputs["Alpha"] for w in (m, pin)], parts))
        def put(q, show):
            for i, (F, (g, x, parts)) in enumerate(zip(frames(q), G)):
                g.matrix_world = flat(F[0, 3], F[1, 3], sum(q[:i + 1]), .10 * i + (-.0 if not ghost else -.02))
                for w in x: w.default_value = max(.02, show[i] * alpha)
                for o in parts: o.hide_render = show[i] < .02
        return put
    arm, ghost = links(1.), links(.35, True)
    base = f.group(f.done(f.box((.62, .5, .08), (0, .14, .04)), f.STILL, .02), f.done(f.box((.22, .2, H + .02), (0, .20, H / 2)), f.STILL, .02), f.done(f.cylinder(.14, .2, (0, .16, H), "y"), f.STILL, .01))
    # grid of 100 mm with its two axes
    thin, _ = glow(f, (.16, .20, .25), .55); axis, _ = glow(f, (.55, .62, .70), .9); grid = []
    for k in range(0, 8): grid += [(Ray(f, thin, .0035), P(100 * k, 0, -.34), P(100 * k, 700, -.34)), (Ray(f, thin, .0035), P(0, 100 * k, -.34), P(700, 100 * k, -.34))]
    grid += [(Ray(f, axis, .008), P(0, 0, -.33), P(720, 0, -.33)), (Ray(f, axis, .008), P(0, 0, -.33), P(0, 740, -.33))]; [r.put(p, q) for r, p, q in grid]; ink = f.flat((.55, .62, .70), 1.1); up = []
    def tag(text, at, size=.11, m=ink): o = label(f, text, at, size, m); o.rotation_euler = (pi / 2, 0, 0); return o
    for k in (200, 400, 600): up += [tag(str(k), P(k, -28, -.33), .085), tag(str(k), P(-42, k, -.33), .085)]
    up += [tag("x", P(712, 26, -.33)), tag("y", P(24, 640, -.33))]; plane = [r.o for r, _, _ in grid] + up + list(base.children)
    hot = [glow(f, c, 1.7)[0] for c in COLOUR]; blue, red, grey = glow(f, BLUE, 2.)[0], glow(f, RED, 2.)[0], glow(f, (.5, .55, .6), .7)[0]
    seg = [[Ray(f, hot[i], .022) for i in range(3)] for _ in range(2)]; drop = [Ray(f, grey, .005) for _ in range(6)]; dash = [Ray(f, grey, .006) for _ in range(3)]; arcs = [Wire(f, 25, hot[i], .012) for i in range(3)]; names = [tag("θ" + "₁₂₃"[i], (0, 0, 0), .13, f.flat(COLOUR[i], 1.6)) for i in range(3)]
    spot = f.done(f.ball(.055), blue, 0); target = f.done(f.ball(.055), red, 0); ring = Wire(f, 48, blue, .012, True); spot.visible_shadow = target.visible_shadow = False
    tri = [triad(f, .42) for _ in range(4)]; tn = [tag(str(i), (0, 0, 0), .12, f.flat(WHITE, 1.4)) for i in range(4)]; far = Ray(f, red, .012); way_r = Ray(f, grey, .008); tag_r = tag("r", (0, 0, 0), .15, f.flat(WHITE, 1.6)); trail = Wire(f, 60, hot[0], .008)
    cloud = Picture(f, len(CLOUD), 1.2, space=True); C3 = np.array([P(x, y, .30) for x, y in CLOUD])
    # order of turning and moving: two paths of a frame
    paths = [triad(f, .55) for _ in range(2)]; way = [Ray(f, hot[0], .014), Ray(f, hot[2], .014)]; plab = [tag("turn, then move", (0, 0, 0), .12, f.flat(ORANGE, 1.5)), tag("move, then turn", (0, 0, 0), .12, f.flat(GREEN, 1.5))]
    # arm with six joints: every link is drawn from its four numbers
    robot = []; tone = [f.MOVES, f.DRIVEN, f.material("green", (.03, .50, .26), .2, .32)]
    for i, (d, l, al) in enumerate(SIX):
        I = np.linalg.inv(dh(0, d, l, al)); s = lambda v: Vector(I[:3, :3] @ np.array(v) * K6 + I[:3, 3] * K6); o, p = s((0, 0, 0)), s((0, 0, d)); e = Vector((0, 0, 0)); parts = []; zdir = Vector(I[:3, 2]); rad = .085 if i < 3 else .062
        for u, v in ((o, p), (p, e)):
            if (v - u).length > .01: c = f.done(f.cylinder(rad * .72, (v - u).length), tone[i % 3], .006); c.matrix_world = Matrix.Translation((u + v) / 2) @ (v - u).to_track_quat("Z", "Y").to_matrix().to_4x4(); parts.append(c)
        c = f.done(f.cylinder(rad * 1.12, rad * 2.9), f.STILL if i else f.PIN, .012); c.matrix_world = Matrix.Translation(o) @ zdir.to_track_quat("Z", "Y").to_matrix().to_4x4(); parts.append(c); robot.append(f.group(*parts))
    foot = f.done(f.cylinder(.24, .08, (0, 0, .04)), f.STILL, .015); six3 = [triad(f, .26, False) for _ in range(7)]
    cut = (a["order"], a["dh"], a["workspace"]); flags = lambda x, *beats: any(a[b] <= x < n[b] for b in beats)
    def pose(t):
        close(max(ease(1 - abs(t - c) / .45) for c in cut)); D, O = flags(t, "dh", "dh_matrix", "six"), flags(t, "order", "order_numbers"); E, W = a["error"], a["workspace"]
        alone = ease((t - a["one"]) / .8) * ease((a["chain"] + 1.4 - t) / .8); alone3 = ease((t - a["one"]) / .8) * ease((n["chain"] - 1.8 - t) / .8); q = list(Q); q[0] = one_angle(t)
        if W <= t < n["workspace"]:
            z = ease((t - W - 1.4) / 1.) * ease((n["workspace"] - 1.6 - t) / 1.); q = [x + z * (sin(k * (t - W)) * s + m) for x, k, s, m in zip(q, (1.7, 2.3, 2.9), (.7, 1.3, 1.1), (.3, -.5, .2))]
        arm(q, (0, 0, 0) if D or O else (1, 1 - alone, 1 - alone3)); g = [0., 0., 0.]
        for i in range(3): g[i] = radians(10) * ease((t - ERR[i]) / .8) * ease(((ERR + [n["error_numbers"] - .3])[i + 1] - .1 - t) / .5)
        cal = ease((t - a["calibrate"] - 1.) / .8) * ease((n["calibrate"] - .1 - t) / .6); g[0] += radians(10) * cal; same = ease((t - a["calibrate"] - 7.4) / 1.2) if t < n["calibrate"] + 1. else 0.; arm([q[0] + g[0] * same, *q[1:]], (1, 1, 1)) if same > 0 else None; bad = max(g) > .001; ghost([x + y for x, y in zip(Q, g)], [1. - same if bad else 0.] * 3 if not (D or O) else (0, 0, 0)); q[0] += g[0] * same; F = frames(q); G = frames([x + y for x, y in zip(Q, g)])
        tip = F[3][:2, 3] if alone < .5 else F[1][:2, 3]; hand = not (D or O); spot.hide_render = not hand; spot.matrix_world = Matrix.Translation(P(*(F[3][:2, 3] if alone3 < .01 else F[1][:2, 3] if alone > .99 else F[2][:2, 3] if alone < .01 else tip), .34)) if hand else Matrix()
        target.hide_render = not bad or D or O or same > .99
        if not target.hide_render: target.matrix_world = Matrix.Translation(P(*G[3][:2, 3], .34)); far.put(P(*F[3][:2, 3], .34), P(*G[3][:2, 3], .34))
        else: far.hide()
        k = max((ease((t - ERR[i] + .6) / .6) * ease(((ERR + [n["error_numbers"] - .3])[i + 1] - .7 - t) / .5), i) for i in range(3)); i = k[1]; k = k[0] if E < t < n["error_numbers"] else 0.; tag_r.hide_render = k < .01
        if k > .01: o = F[i][:2, 3]; h = F[3][:2, 3]; way_r.put(P(*o, .36), P(*(o + (h - o) * k), .36)); w = (h - o) / np.hypot(*(h - o)); m = o + (h - o) * .35 + 85 * np.array([-w[1], w[0]]); tag_r.location = P(*m, .36); tag_r.scale = (k, k, k)
        else: way_r.hide()
        for o in plane: o.hide_render = D or (O and o in base.children[:])
        # angles and their names
        for i in range(3):
            k = ease((t - .4) / .6) * ease((a["sum"] + .4 - t) / .5) * ease(2 - 2 * (0, alone, alone3)[i]) if hand else 0.
            if k > .01:
                x, y = F[i][:2, 3]; d0 = sum(q[:i]); d1 = d0 + q[i] * k; arcs[i].put([P(x + 85 * cos(b), y + 85 * sin(b), .30) for b in np.linspace(d0, d1, 25)]); m = d0 + radians(14) if q[i] < 0 else d0 + q[i] / 2; names[i].location = P(x + (165 if i == 0 else 122) * cos(m), y + (165 if i == 0 else 122) * sin(m), .30); names[i].scale = (k, k, k); names[i].hide_render = False; dash[i].put(P(x, y, .28), P(x + 150 * k * cos(d0), y + 150 * k * sin(d0), .28))
            else: arcs[i].hide(); names[i].hide_render = True; dash[i].hide()
        # parts of x and y
        for r in drop: r.hide()
        for S in seg: [r.hide() for r in S]
        if a["one"] + 1. < t < n["circle"] - .1:
            x, y = F[1][:2, 3]; k = ease((t - a["one"] - 2.6) / 1.) * ease((n["circle"] - .2 - t) / .5); seg[0][0].put(P(0, 0, .32), P(x * k, 0, .32)); seg[1][0].put(P(x, y - y * k, .32), P(x, y, .32)) if k > .01 else None
        for c, beat in enumerate(("sum_x", "sum_y")):
            b, e = a[beat], n["sum_y"]
            if b < t < e:
                for i in range(3):
                    k = ease((t - b - 1.2 - 1.9 * i) / 1.) * ease((e - .1 - t) / .5); u, v = F[i][:2, 3], F[i + 1][:2, 3]
                    if k < .01: continue
                    if c == 0: seg[0][i].put(P(u[0], -45, .40), P(u[0] + (v[0] - u[0]) * k, -45, .40)); drop[i].put(P(v[0], v[1], .30), P(v[0], v[1] + (-45 - v[1]) * k, .30))
                    else: seg[1][i].put(P(560, u[1], .40), P(560, u[1] + (v[1] - u[1]) * k, .40)); drop[3 + i].put(P(v[0], v[1], .30), P(v[0] + (560 - v[0]) * k, v[1], .30))
        # frames of the links
        k = ease((t - a["frames"] - 3.4) / .8) * ease((a["order"] - .1 - t) / .4)
        for i in range(4):
            on = hand and k > .01; visible(tri[i], on); tn[i].hide_render = not on
            if on: x, y = F[i][:2, 3]; m = sum(q[:i]); tri[i].matrix_world = flat(x, y, m, .40) @ Matrix.Diagonal((k, k, k, 1)); tn[i].location = P(*((x + 58 * sin(m), y - 58 * cos(m)) if i else (-60, -42)), .42)
        # turn and move
        for j in range(2):
            visible(paths[j], O); plab[j].hide_render = not O; way[j].hide()
            if O:
                s = t - a["order"] - (9.5 if j == 0 else 12.6); u, v = ease(s / 1.1), ease((s - 1.3) / 1.2); an, mv = (u, v) if j == 0 else (v, u); x, y = (300 * mv * cos(Q[0]), 300 * mv * sin(Q[0])) if j == 0 else (300 * mv, 0)
                paths[j].matrix_world = flat(x, y, Q[0] * an, .30 + .05 * j); plab[j].hide_render = v < .5; plab[j].location = P(x + 150, y + (-14 if j == 0 else -45), .3)
                if mv > .01: way[j].put(P(0, 0, .30), P(x, y, .30))
        # the ring around the place where the hand should be
        k = ease((t - a["next"] - 10.6) / .6) * ease((END - .5 - t) / .5)
        if k > .01: ring.put([P(HAND[0] + (26 + 5 * sin(4 * t)) * k * cos(b), HAND[1] + (26 + 5 * sin(4 * t)) * k * sin(b), .42) for b in np.arange(48) * 2 * pi / 48])
        else: ring.hide()
        trail.hide()
        if a["circle"] < t < n["circle"] + .0:
            B = np.linspace(Q[0], Q[0] + radians(75) * ease((t - a["circle"] - .3) / 2.2), 60)
            if t > a["circle"] + .4: trail.put([P(300 * cos(b), 300 * sin(b), .28) for b in B])
        # workspace
        m = count(t) if W <= t < n["workspace"] else 0; m2 = m * ease((n["workspace"] - .1 - t) / .6); cloud.put(C3, np.where(np.arange(len(C3)) < m2, .016, 0.), BLUE)
        # arm with six joints
        foot.hide_render = not D; R = frames(six(t), SIX) if D else None
        for i, g6 in enumerate(robot):
            visible(g6, D)
            if D: M = Matrix(R[i + 1].tolist()); M.translation = M.translation * K6; g6.matrix_world = M
        for i, g6 in enumerate(six3):
            on = D and t > a["dh"] + 5.; visible(g6, on)
            if on: k = ease((t - a["dh"] - 5. - .3 * i) / .5); M = Matrix(R[i].tolist()); M.translation = M.translation * K6; g6.matrix_world = M @ Matrix.Diagonal((max(k, .001),) * 3 + (1,)) @ Matrix.Diagonal((1.25,) * 3 + (1,))
        if D: look((.42, 0, .95), .95, 20, -62 + 5 * sin((t - a["dh"]) * .2))
        else:
            z = ease((t - W - 1.) / 1.6) * ease((n["workspace"] + .6 - t) / 1.6) if t >= W else 0; look(near.lerp(Vector((.62, 0, 1.45)), z), WIDE + .30 * z, HIGH, -90)
    return pose
