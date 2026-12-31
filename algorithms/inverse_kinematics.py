"""Inverse kinematics: from the place of the hand to the joint angles. Two links (300 and 250 mm) in closed form with two elbows; the Jacobian and Newton's method; the singularity of the straight arm and damped least squares; cyclic coordinate descent and the null space with a third link of 150 mm.
All numbers in the picture are calculated here (see also algorithms/inverse_by_hand.py). The times come from the spoken text in youtube/algorithms.json."""
import json, os
from math import acos, atan2, cos, degrees, hypot, pi, radians, sin
import numpy as np
from motion.equation import BLUE, GREY, WHITE, Sheet, curtain, minus, num
from motion.light import Ray, Wire, ease
from motion.planar import COLOUR, GREEN, ORANGE, RED, YELLOW, Arrow, P, Plane, fk, jac, unit

TEXT = next(x for x in json.load(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "youtube/algorithms.json"))) if "inverse_kinematics" in x["film"])
END = TEXT["seconds"]; A = dict(zip(TEXT["beats"], TEXT["at"])); N = dict(zip(TEXT["beats"], [*TEXT["at"][1:], END]))
L2, L3, GOAL = (300., 250.), (300., 250., 150.), np.array([350., 300.]); rad = np.radians; deg = np.degrees
def closed(p, side=1):
    """The two angles of the arm with two links for a place p."""
    c = min(1., max(-1., (p @ p - L2[0] ** 2 - L2[1] ** 2) / (2 * L2[0] * L2[1]))); q2 = side * acos(c); return np.array([atan2(p[1], p[0]) - atan2(L2[1] * sin(q2), L2[0] + L2[1] * cos(q2)), q2])
UP, DOWN = closed(GOAL), closed(GOAL, -1); COS = (GOAL @ GOAL - 300 ** 2 - 250 ** 2) / (2 * 300 * 250); BETA = atan2(GOAL[1], GOAL[0]); ALPHA = BETA - UP[0]
STEP = [rad([20., 60.])]      # Newton's method
for _ in range(3): STEP.append(STEP[-1] + np.linalg.solve(jac(STEP[-1], L2), GOAL - fk(STEP[-1], L2)[-1]))
WRONG = [GOAL - fk(q, L2)[-1] for q in STEP]; HOW = [float(np.hypot(*e)) for e in WRONG]; J0, I0 = jac(STEP[0], L2), np.linalg.inv(jac(STEP[0], L2)); D0 = STEP[1] - STEP[0]
FLAT = rad([30., 2.]); PULL = -10 * unit(radians(31)); JF = jac(FLAT, L2); HUGE = np.linalg.solve(JF, PULL); CALM = JF.T @ np.linalg.solve(JF @ JF.T + 50. ** 2 * np.eye(2), PULL)
NEAR = fk(FLAT, L2)[-1] + PULL; DAMP = [FLAT]      # the damped steps, repeated
for _ in range(15): j = jac(DAMP[-1], L2); DAMP.append(DAMP[-1] + j.T @ np.linalg.solve(j @ j.T + 2500 * np.eye(2), NEAR - fk(DAMP[-1], L2)[-1]))
LEFT = [float(np.hypot(*(NEAR - fk(q, L2)[-1]))) for q in DAMP]; JUMP = float(np.hypot(*(NEAR - fk(FLAT + HUGE, L2)[-1])))
def turns(q, rounds):
    """Cyclic coordinate descent: every pose on the way, with the joint that turned."""
    out = [(q, None, 0.)]
    for _ in range(rounds):
        for i in (2, 1, 0):
            F = fk(q, L3); h, g = F[-1] - F[i], GOAL - F[i]; d = (atan2(g[1], g[0]) - atan2(h[1], h[0]) + pi) % (2 * pi) - pi; q = q.copy(); q[i] += d; out.append((q, i, d))
    return out
CCD = turns(rad([30., 40., -20.]), 4); MISS = [float(np.hypot(*(GOAL - fk(q, L3)[-1]))) for q, _, _ in CCD]; F0 = fk(CCD[0][0], L3); TO = degrees(atan2(*(GOAL - F0[2])[::-1])); FROM = degrees(atan2(*(F0[3] - F0[2])[::-1]))
def elbow(phi): q = closed(GOAL - 150 * unit(phi)); return np.array([*q, phi - q.sum()])      # three links with the hand at the goal, the last one in the direction phi
LAST = CCD[-1][0]; PHI = float(LAST.sum()); LEVEL = elbow(0.); JN = jac(LEVEL, L3); ZERO = np.cross(JN[0], JN[1]); ZERO = ZERO / ZERO[2]
assert abs(COS - .4) < 1e-9 and np.allclose(fk(DOWN, L2)[-1], GOAL) and np.allclose(JN @ ZERO, 0) and np.allclose(elbow(PHI), LAST, atol=2e-3)
d1 = lambda v, k=1: num(float(v), k) + "°"

def words(f):
    s = Sheet(f); a, n, X, dim = A, N, 96, GREY; G = lambda v: [(num(v[0]), WHITE)]
    def chapter(k, name, first, last): s.line(X, 118, [(f"{k}  ", BLUE), (name, WHITE)], a[first], n[last] - .1, 50, True)
    J = lambda M, k=1: [[num(v, k) for v in r] for r in M]; cols = lambda i, j: COLOUR[j]; T1, T2 = ("θ₁", ORANGE), ("θ₂", YELLOW)
    for i, l in enumerate(("Inverse", "kinematics")): s.line(X, 330 + 128 * i, [(l, WHITE)], 0., n["problem"] - .1, 112, True)
    s.line(X, 540, [("from the hand to the joint angles", BLUE)], 0., n["problem"] - .1, 40, True); s.line(X, 660, [("hand:  x, y", BLUE)], 1.6, n["problem"] - .1, 42); s.line(X, 722, [("θ₁ = ?    ", ORANGE), ("θ₂ = ?", YELLOW)], 3.4, n["problem"] - .1, 42)
    # closed form
    chapter(1, "Two links: a triangle", "two", "theta1"); b, e = a["two"], n["theta2"] - .1
    s.line(X, 215, [("links:  ", dim), ("l₁ = 300 mm", ORANGE), (",  ", dim), ("l₂ = 250 mm", YELLOW)], b + 3., n["theta1"] - .1, 36); s.line(X, 268, [("target:  ", dim), ("x = 350 mm,  y = 300 mm", BLUE)], b + 7.4, n["theta1"] - .1, 36)
    s.line(X, 390, [("r² = ", BLUE), ("x² + y²", WHITE)], a["triangle"] + 5.6, e, 42); s.line(X, 452, [("   = 350² + 300² = ", WHITE), ("212 500", BLUE)], a["theta2"] + .6, e, 40)
    b = a["law"]; z = s.line(X, 575, [("cos ", WHITE), T2, (" = (", WHITE), ("r²", BLUE), (" − ", dim), ("l₁²", ORANGE), (" − ", dim), ("l₂²", YELLOW), (") / (2 ", WHITE), ("l₁", ORANGE), (" ", dim), ("l₂", YELLOW), (")", WHITE)], b + 2.6, e, 42); b = a["theta2"]
    s.line(X, 640, [("          = (", WHITE), ("212 500", BLUE), (" − ", dim), ("90 000", ORANGE), (" − ", dim), ("62 500", YELLOW), (") / 150 000", WHITE)], b + 4.6, e, 38); s.line(X, 702, [("          = 60 000 / 150 000 = 0.4", WHITE)], b + 11., e, 38); s.line(X, 800, [T2, (" = arccos 0.4 = ", WHITE), (d1(degrees(UP[1])), YELLOW)], b + 13.4, e, 44)
    b, e = a["theta1_letters"], n["theta1"] - .1; s.line(X, 390, [("β", BLUE), ("  direction to the target", dim)], b + 2.6, e, 34); s.line(X, 444, [("     tan β = y / x", WHITE)], b + 3.2, e, 34); s.line(X, 520, [("α", GREEN), ("  between this line and link 1", dim)], b + 6., e, 34); s.line(X, 574, [("     tan α = ", WHITE), ("l₂ sin θ₂ / (l₁ + l₂ cos θ₂)", WHITE)], b + 6.6, e, 34); s.line(X, 712, [T1, (" = ", WHITE), ("β", BLUE), (" − ", WHITE), ("α", GREEN)], b + 9.2, e, 44)
    b = a["theta1"]; s.line(520, 444, [("=  300 / 350,   ", dim), ("β = " + d1(degrees(BETA)), BLUE)], b + .8, e, 34); s.line(X, 626, [(f"               =  {num(250 * sin(UP[1]))} / 400,   ", dim), ("α = " + d1(degrees(ALPHA)), GREEN)], b + 3., e, 34); s.line(X, 778, [("    = ", WHITE), (d1(degrees(BETA)), BLUE), (" − ", WHITE), (d1(degrees(ALPHA)), GREEN), (" = ", WHITE), (d1(degrees(UP[0])), ORANGE)], b + 5., e, 44)
    # two answers or none
    chapter(2, "Two answers, or none", "elbow", "reach"); b, e = a["elbow"], n["reach"] - .1; s.line(X, 215, [("cos θ₂ = cos (−θ₂)", WHITE)], b + .6, e, 40)
    for i, (q, k) in enumerate(((UP, 1.4), (DOWN, 3.8))): s.line(X, 310 + 62 * i, [(f"answer {i + 1}:   ", dim), ("θ₁ = " + d1(degrees(q[0])), ORANGE), ("    θ₂ = " + d1(degrees(q[1])), YELLOW)], b + k, e, 38)
    b = a["reach"]; s.line(X, 500, [("no answer if   ", dim), ("r", BLUE), (" > ", WHITE), ("l₁", ORANGE), (" + ", WHITE), ("l₂", YELLOW)], b + 1.8, e, 40); far = FAR @ FAR; s.line(X, 590, [(f"x = {FAR[0]:.0f},  y = {FAR[1]:.0f}:   r = {num(far ** .5)} mm  >  550 mm", BLUE)], b + 4., e, 34); s.line(X, 650, [("cos θ₂ = ", WHITE), (num((far - 152500) / 150000, 2), RED), ("  is larger than 1", dim)], b + 5.4, e, 36); s.line(X, 760, [("also none if   ", dim), ("r", BLUE), (" < ", WHITE), ("l₁", ORANGE), (" − ", WHITE), ("l₂", YELLOW), (" = 50 mm:   cos θ₂ < −1", WHITE)], b + 6.6, e, 36)
    # Jacobian
    chapter(3, "The Jacobian", "jacobian_idea", "jacobian"); b, e = a["jacobian_idea"], n["jacobian"] - .1; s.line(X, 215, [("turn one joint a little: where does the hand go?", dim)], b + 4.4, e, 34); s.line(X, 268, [("at a right angle to the line from the joint to the hand", WHITE)], b + 8.6, e, 32)
    b = a["jacobian"]; z = s.line(X, 455, [("J = ", WHITE)], b + 1., e, 42); s.matrix(z, 420, [["−y", "−(y − y₂)"], ["x", "x − x₂"]], cols, b + 1., e, 42); s.line(X, 590, [("column 1: joint 1", ORANGE), ("     column 2: joint 2", YELLOW)], b + 3.2, e, 34); s.line(X, 645, [("upper row: Δx,   lower row: Δy", dim)], b + 6.6, e, 34)
    s.line(X, 740, [("x, y: hand     x₂, y₂: joint 2", dim)], b + 1.6, e, 32); s.line(X, 830, [("x = l₁ cos θ₁ + l₂ cos (θ₁+θ₂)", WHITE)], b + 11., e, 36); s.line(X, 884, [("y = l₁ sin θ₁ + l₂ sin (θ₁+θ₂)", WHITE)], b + 11.4, e, 36)
    # Newton
    chapter(4, "Newton's method", "newton_letters", "newton"); b, e = a["newton_letters"], n["newton"] - .1; s.line(X, 200, [("J", WHITE), (" · ", dim), ("Δθ", ORANGE), (" = ", WHITE), ("movement of the hand", dim)], b + .8, e, 36); s.line(X, 262, [("Δθ", ORANGE), (" = ", WHITE), ("J⁻¹", WHITE), (" · ", dim), ("e", RED), ("          e = target − hand", dim)], b + 6.4, e, 42)
    b = a["start"]; s.line(X, 345, [("θ₁ = 20°", ORANGE), (",   ", dim), ("θ₂ = 60°", YELLOW), ("     hand ", dim), (f"{num(fk(STEP[0], L2)[-1][0])} / {num(fk(STEP[0], L2)[-1][1])}", BLUE)], b + 2., e, 32); z = s.line(X, 440, [("e = ", RED)], b + 10., e, 34); H0 = fk(STEP[0], L2)[-1]; z = s.matrix(z, 415, [[f"350 − {num(H0[0])}"], [f"300 − {num(H0[1])}"]], WHITE, b + 10., e, 30); z = s.line(z + 12, 440, [("= ", WHITE)], b + 10.6, e, 34); s.matrix(z, 415, [[num(WRONG[0][0])], [num(WRONG[0][1])]], RED, b + 10.6, e, 30)
    b = a["inverse"]; z = s.line(X, 565, [("J = ", WHITE)], b - 2.6, e, 34); z = s.matrix(z, 540, J(J0), cols, b - 2.6, e, 30); z = s.line(z + 30, 565, [("J⁻¹ = ", WHITE)], b + .3, e, 34); s.matrix(z, 540, J(I0, 5), WHITE, b + .3, e, 30)
    z = s.line(X, 690, [("Δθ = ", WHITE)], b + 1.8, e, 34); z = s.matrix(z, 665, [[f"{num(I0[i, 0], 5)} · {num(WRONG[0][0])} + {num(I0[i, 1], 5) if I0[i, 1] > 0 else "(" + num(I0[i, 1], 5) + ")"} · ({num(WRONG[0][1])})"] for i in range(2)], WHITE, b + 1.8, e, 26); z = s.line(X, 810, [("     = ", WHITE)], b + 3.4, e, 34); z = s.matrix(z, 785, [[num(v, 4)] for v in D0], lambda i, j: COLOUR[i], b + 3.4, e, 30); z = s.line(z + 12, 810, [("rad  = ", WHITE)], b + 4.6, e, 34); s.matrix(z, 785, [[d1(degrees(v))] for v in D0], lambda i, j: COLOUR[i], b + 4.6, e, 30)
    b = a["newton"]
    for i, (x, k) in enumerate(zip((X, 390, 684), (2.6, 5.4, 8.2))): s.line(x, 925, [(("start", "step 1", "step 2")[i], dim)], b + k, e, 30); s.line(x, 970, [(d1(degrees(STEP[i][0])), ORANGE), ("  ", dim), (d1(degrees(STEP[i][1])), YELLOW)], b + k, e, 30); s.line(x, 1018, [("|e| = " + num(HOW[i], 1 if i < 2 else 2) + " mm", RED)], b + k, e, 32)
    # singularity
    chapter(5, "Where it fails: singularity", "singular", "singular_numbers"); b, e = a["singular"], n["singular_numbers"] - .1; s.line(X, 225, [("det J", WHITE), (" = ", WHITE), ("l₁", ORANGE), (" · ", dim), ("l₂", YELLOW), (" · sin ", WHITE), T2], b + 1.8, e, 44)
    s.line(X, 290, [("θ₂ = 0:   det J = 0,   no inverse", RED)], b + 6.4, e, 36); b = a["singular_numbers"]; s.line(X, 400, [("θ₂ = 2°:   ", YELLOW), (f"det J = 300 · 250 · 0.0349 = 2 617", WHITE)], b + .4, e, 34); s.line(X, 452, [(f"θ₂ = 60°:  det J = 300 · 250 · 0.866 = 64 952", dim)], b + .8, e, 34)
    z = s.line(X, 575, [("J = ", WHITE)], b + 1.2, e, 34); z = s.matrix(z, 550, J(JF), cols, b + 1.2, e, 30); z = s.line(z + 30, 575, [("e = ", RED)], b + 2.4, e, 34); s.matrix(z, 550, [[num(v)] for v in PULL], RED, b + 2.4, e, 30); z = s.line(X, 710, [("Δθ = J⁻¹ · e = ", WHITE)], b + 5.2, e, 36); s.matrix(z, 685, [[d1(degrees(v))] for v in HUGE], RED, b + 5.2, e, 32); s.line(X, 830, [("error:  ", dim), ("10 mm", WHITE), ("  →  ", dim), (num(JUMP, 0) + " mm", RED)], b + 11.8, e, 40)
    chapter(6, "Damped least squares", "damped", "damped_numbers"); b, e = a["damped"], n["damped_numbers"] - .1; s.line(X, 235, [("Δθ", ORANGE), (" = Jᵀ · (J · Jᵀ + ", WHITE), ("λ² · I", BLUE), (")⁻¹ · ", WHITE), ("e", RED)], b + .8, e, 44); s.line(X, 300, [("Jᵀ: rows and columns exchanged,   I: identity matrix", dim)], b + 2., e, 30)
    b = a["damped_numbers"]; JJ = JF @ JF.T; z = s.line(X, 420, [("J · Jᵀ = ", WHITE)], b + .1, e, 34); s.matrix(z, 395, [[f"{v:,.0f}".replace(",", " ").replace("-", "−") for v in r] for r in JJ], WHITE, b + .1, e, 30); s.line(X, 540, [("λ = 50 mm:   λ² = 2 500", BLUE)], b + .5, e, 36)
    z = s.line(X, 650, [("Δθ = ", WHITE)], b + 3.4, e, 36); z = s.matrix(z, 625, [[d1(degrees(v))] for v in CALM], GREEN, b + 3.4, e, 32); z = s.line(z + 30, 650, [("instead of ", dim)], b + 4.6, e, 34); s.matrix(z, 625, [[d1(degrees(v))] for v in HUGE], RED, b + 4.6, e, 32)
    for i, k in enumerate((1, 5, 10, 15)): s.line(X, 780 + 54 * i, [(f"step {k}", dim)], b + DT + DS * k / 15, e, 34); s.line(250, 780 + 54 * i, [("error " + num(LEFT[k], 1 if k < 15 else 2) + " mm", GREEN)], b + DT + DS * k / 15, e, 34)
    # cyclic coordinate descent
    chapter(7, "Cyclic coordinate descent", "ccd", "ccd_numbers"); b, e = a["ccd"], n["ccd_numbers"] - .1; s.line(X, 205, [("no matrix, one joint after the other: ", dim), ("3", GREEN), (", ", dim), ("2", YELLOW), (", ", dim), ("1", ORANGE), (", ", dim), ("3 …", GREEN)], b + 2., e, 34)
    s.line(X, 285, [("Δθᵢ", WHITE), (" = ", WHITE), ("direction to the target", BLUE), (" − ", WHITE), ("direction to the hand", RED)], b + 5., e, 36); s.line(X, 337, [("both seen from joint i", dim)], b + 5.4, e, 30); b = a["ccd_numbers"]; s.line(X, 400, [("links:  ", dim), ("l₁ = 300", ORANGE), (",  ", dim), ("l₂ = 250", YELLOW), (",  ", dim), ("l₃ = 150 mm", GREEN)], b + .6, e, 34); s.line(X, 452, [("start:  ", dim), ("θ₁ = 30°", ORANGE), (",  ", dim), ("θ₂ = 40°", YELLOW), (",  ", dim), ("θ₃ = −20°", GREEN)], b + 3.6, e, 34); s.line(X, 540, [("joint 3:   ", GREEN), (d1(TO), BLUE), (" − ", WHITE), (d1(FROM), RED), (" = ", WHITE), (d1(degrees(CCD[1][2])), GREEN)], CT[1] - .7, e, 36)
    s.line(X, 630, [("round 1", dim)], b + 6.6, e, 32); s.line(500, 630, [("round 2", dim)], CT[4] - .2, e, 32); s.line(X, 685, [("start", WHITE)], b + 6.6, e, 34); s.line(260, 685, [(num(MISS[0]) + " mm", RED)], b + 6.6, e, 34)
    for r_ in range(2):
        for j in range(3): k = 1 + 3 * r_ + j; t = CT[k] + CD * .8; y = 740 + 55 * j; s.line(X + 404 * r_, y, [(f"joint {3 - j}", COLOUR[2 - j])], t, e, 34); s.line(260 + 404 * r_, y, [(num(MISS[k]) + " mm", RED)], t, e, 34)
    # null space
    chapter(8, "One joint more: null space", "null", "null_numbers"); b, e = a["null"], n["null_numbers"] - .1; s.line(X, 205, [("3 joints, but only x and y", WHITE), (":  redundant, infinitely many solutions", dim)], b + 1.6, e, 34); s.line(X, 300, [("J · Δθ = 0", WHITE), ("     the hand stays", dim)], b + 11.4, e, 44)
    b = a["null_numbers"]; z = s.line(X, 435, [("J = ", WHITE)], a["null"] + 7.8, e, 36); s.matrix(z, 410, J(JN), cols, a["null"] + 7.8, e, 34); s.line(X, 540, [("at  ", dim), ("θ₁ = " + d1(degrees(LEVEL[0])), ORANGE), (",  ", dim), ("θ₂ = " + d1(degrees(LEVEL[1])), YELLOW), (",  ", dim), ("θ₃ = " + d1(degrees(LEVEL[2])), GREEN)], a["null"] + 8.6, e, 32); z = s.line(X, 670, [("Δθ = ", WHITE)], b + 1., e, 36); s.matrix(z, 640, [[num(v, 2) + "°"] for v in ZERO], lambda i, j: COLOUR[i], b + 1., e, 34)
    for i, w in enumerate(("Δx", "Δy")): s.line(X, 830 + 60 * i, [(w + ":  ", dim)] + [q for j in range(3) for q in ((" · ".join(num(v, m) if v > -.01 or (j == 0 and m == 1) else "(" + num(v, m) + ")" for v, m in ((JN[i, j], 1), (ZERO[j], 2))), COLOUR[j]), (" + " if j < 2 else " ≈ ", dim))] + [("0", WHITE)], b + 7. + .8 * i, e, 32)
    b, e = a["next"], END - .3; s.line(X, 118, [("What if nothing is exact?", WHITE)], b, e, 50, True); s.line(X, 230, [("so far:  ", dim), ("exact angles, exact places", WHITE)], b + .4, e, 38); s.line(X, 290, [("in reality:  ", dim), ("noisy sensors", RED)], b + 2., e, 38); s.line(X, 390, [("next:  ", dim), ("Bayes filter", BLUE)], b + 8., e, 44)

DT, DS = 11.4, 7.4; FAR = np.array([500., 420.]); CD = 1.; CT = [A["ccd_numbers"] + k for k in (0., 9.9, 12.4, 14.5, 16.3, 17.1, 17.9)]      # when the joints turn
def track(keys, t):
    """keys: (time, seconds, pose): from that time on the arm goes to the pose."""
    q = keys[0][2]
    for a, d, p in keys[1:]: q = q + (p - q) * ease((t - a) / d) if t > a else q
    return q
a_ = A; WIG = lambda t, b: sin(2 * pi * (t - b) / 1.6) * ease((t - b) / .3) * ease((b + 3.2 - t) / .3) if b < t < b + 3.2 else 0.
KEYS = [(0, 0, STEP[0]), (a_["triangle"], 1.6, UP), (a_["elbow"] + 3.4, 1.8, DOWN), (a_["reach"] + 1.4, 1.8, closed(FAR / np.hypot(*FAR) * 549.99, -1)), (a_["jacobian_idea"], 1.8, STEP[0]), (a_["newton"] + 4., 1., STEP[1]), (a_["newton"] + 6.8, 1., STEP[2]), (a_["singular"] + 5., 2., FLAT), (a_["singular_numbers"] + 5.6, 1., FLAT + HUGE), (a_["damped"] + .4, 1.4, FLAT), (a_["ccd"] - .02, .01, CCD[0][0][:2]), (a_["next"] - .02, .01, STEP[0])]
K3 = [(0, 0, CCD[0][0])] + [(CT[k], CD if k < 4 else .7, CCD[k][0]) for k in range(1, 7)]
FIRST = [(0, 0, CCD[0][0])] + [(a_["ccd"] + k, 1.4, CCD[i + 1][0]) for i, k in enumerate((5.4, 8.6, 10.6))] + [(a_["ccd_numbers"] - .6, 1.2, CCD[0][0])]

def build(f):
    f.seconds = END; a, n = A, N; s = Plane(f); words(f); close = curtain(f); two, ghost, three = s.arm(L2), s.arm(L2, .35), s.arm(L3); grey = s.shine((.5, .55, .6), .8); blue, red, green = s.shine(BLUE), s.shine(RED), s.shine(GREEN); hot = [s.shine(c) for c in COLOUR]
    hand, goal, gring = s.dot(WHITE, .045), s.dot(BLUE, .035), Wire(f, 48, blue, .012, True); line = [Ray(f, blue, .010), Ray(f, grey, .007), Ray(f, grey, .007)]; tags = {w: s.tag(w, size=z, colour=c) for w, c, z in (("r", BLUE, .15), ("x", BLUE, .13), ("y", BLUE, .13), ("l₁", ORANGE, .14), ("l₂", YELLOW, .14), ("θ₁", ORANGE, .13), ("θ₂", YELLOW, .13), ("β", BLUE, .14), ("α", GREEN, .14), ("e", RED, .15), ("joint 1", ORANGE, .11), ("joint 2", YELLOW, .11), ("550 mm", GREY, .10))}
    arcs = [Wire(f, 25, hot[0], .012), Wire(f, 25, hot[1], .012), Wire(f, 25, blue, .012), Wire(f, 25, green, .012)]; dash = Ray(f, grey, .006); reach = Wire(f, 60, grey, .008); push = [Arrow(f, m) for m in hot]; err = Arrow(f, red); lever = [Ray(f, m, .007) for m in hot]; look = [Ray(f, blue, .009), Ray(f, red, .009)]; path = Wire(f, 40, blue, .006)
    cut = (a["ccd"], a["next"]); on = lambda t, b, e, d=.5: ease((t - b) / d) * ease((e - t) / d)
    def pose(t):
        close(max(ease(1 - abs(t - c) / .45) for c in cut)); C = a["ccd"] <= t < a["next"]; q = track(KEYS, t).copy()
        if a["damped_numbers"] < t < a["ccd"]: u = 15 * min(1., max(0., (t - a["damped_numbers"] - DT) / DS)); i = min(14, int(u)); q = DAMP[i] + (DAMP[i + 1] - DAMP[i]) * ease(u - i)
        for i in range(2): q[i] += radians(7) * WIG(t, a["jacobian_idea"] + 4.6 + 4. * i)
        if t < a["ccd_numbers"] + .6: q3 = track(FIRST, t)
        elif t < a["null"]: q3 = track(K3, t)
        else:
            u = ease((t - a["null"] - 1.4) / 2.2); w = t - a["null"] - 11.8; v = ease(w / 1.) * ease((a["null_numbers"] + .2 - t) / 1.) if w > 0 else 0.; w2 = t - a["null_numbers"] - 7.; v2 = ease(w2 / 1.) * ease((n["null_numbers"] - .3 - t) / 1.) if w2 > 0 else 0.; q3 = elbow(PHI * (1 - u) + radians(48) * (sin(w * 1.5) * v + sin(w2 * 1.5) * v2)) if u > 0 else track(K3, t)
        two(q, 0. if C else 1.); three(q3, 1. if C else 0.); F = fk(q3, L3) if C else fk(q, L2); h = F[-1]; s.ball(hand, h, 1.)
        G2 = on(t, a["elbow"] + 3.2, a["reach"] + 1.6); G3 = on(t, a["damped_numbers"] + 4.4, n["damped_numbers"]); ghost(UP if t < a["reach"] + 2. else FLAT + HUGE, max(G2, G3))
        # the target
        g = GOAL + (FAR - GOAL) * ease((t - a["reach"] - 1.) / 1.4) * ease((a["jacobian_idea"] + 1.4 - t) / 1.2); k = max(on(t, 1.4, a["singular"] + .4), 1. if C else 0.); 
        if a["singular"] + 7. < t < a["ccd"]: g = NEAR; k = on(t, a["singular_numbers"] + 1.6, a["ccd"])
        s.ball(goal, g, k, .44); s.ring(gring, g, 26 + 3 * sin(2 * t), k)
        T = lambda w, at, k: s.name(tags[w], at, k); [setattr(o, "hide_render", True) for o in tags.values()]; [r.hide() for r in (*line, dash, *lever, *look)]; [w.hide() for w in (*arcs, reach, path)]; [r.hide() for r in (*push, err)]
        # triangle
        k = on(t, a["triangle"] + 2.6, a["elbow"] + .2)
        if k > .01: line[0].put(P(0, 0, .32), P(*(GOAL * k), .32)); T("r", GOAL * .56 + (-26, 26), k)
        k = on(t, a["triangle"] + 5.6, a["law"] + .4)
        if k > .01: line[1].put(P(0, 0, .31), P(350 * k, 0, .31)); line[2].put(P(350, 0, .31), P(350, 300 * k, .31)); T("x", (175, -62), k); T("y", (378, 110), k)
        k = on(t, a["two"] + 2.6, a["theta1_letters"] + .3)
        if k > .01: T("l₁", F[1] / 2 + 42 * unit(q[0] + pi / 2), k); T("l₂", (F[1] + F[2]) / 2 + 42 * unit(q[0] + q[1] + pi / 2), k)
        k = max(on(t, .5, a["triangle"]), on(t, a["law"] + 2., a["theta1_letters"]))
        if k > .01: w = q[0]; dash.put(P(*F[1], .28), P(*(F[1] + 150 * k * unit(w)), .28)); s.arc(arcs[1], F[1], 85, w, w + q[1] * k); T("θ₂", F[1] + 124 * unit(w + q[1] / 2), k)
        k = max(on(t, .5, a["triangle"]), on(t, a["theta1_letters"] + 8.8, a["elbow"]))
        if k > .01: s.arc(arcs[0], (0, 0), 150, 0, q[0] * k); T("θ₁", (150, -58), k)
        k = on(t, a["theta1_letters"] + 2., a["elbow"])
        if k > .01: s.arc(arcs[2], (0, 0), 300, 0, BETA * k); T("β", 270 * unit(BETA * .76), k)
        k = on(t, a["theta1_letters"] + 5.6, a["elbow"])
        if k > .01: s.arc(arcs[3], (0, 0), 215, BETA, BETA - ALPHA * k); T("α", 244 * unit(BETA - ALPHA * .42), k)
        k = on(t, a["reach"] + 1.6, a["jacobian_idea"])
        if k > .01: reach.put([P(550 * cos(b), 550 * sin(b), .1) for b in np.linspace(-.12, -.12 + (pi / 2 + .12) * k, 60)]); T("550 mm", (482, 60), k)
        # how the hand moves when one joint turns; drawn at a third of the length
        J = jac(q, L2) if not C else None; keep = (on(t, a["jacobian_idea"] + 8.2, a["newton_letters"]), on(t, a["jacobian_idea"] + 11.6, a["newton_letters"])); sing = on(t, a["singular"] + .8, a["singular_numbers"] + 5.); wob = [on(t, a["jacobian_idea"] + 4.4 + 4. * i, a["jacobian_idea"] + 8. + 4. * i, .3) for i in range(2)]
        if J is not None:
            for i in range(2):
                k = max(keep[i], sing, wob[i])
                if k > .01: d = J[:, i] * .33 * k; push[i].put(h, h + d, .40 + .02 * i); T(f"joint {i + 1}", h + J[:, i] * .33 + ((0, 24), (-34, -26))[i] if t < a["singular"] else h + J[:, i] * .33 + ((-60, 14) if i == 0 else (62, 4)), k)
                k = max(keep[i], wob[i]); lever[i].put(P(*F[i], .33), P(*(F[i] + (h - F[i]) * k), .33)) if k > .01 else None
        k = max(on(t, a["newton_letters"] + 8.6, a["singular"]), on(t, a["singular_numbers"] + 2., a["singular_numbers"] + 5.6))
        if k > .01 and np.hypot(*(g - h)) > 3: err.put(h, h + (g - h) * k, .46); T("e", (g + h) / 2 + (46, 28), k * min(1., max(0., np.hypot(*(g - h)) - 15) / 25))
        # one joint after the other: its lines to the hand and to the target
        for (times, dur) in ((((a["ccd"] + 5.4, 2), (a["ccd"] + 8.6, 1), (a["ccd"] + 10.6, 0)), 1.3), (tuple((CT[k], (2, 1, 0, 2, 1, 0)[k - 1]) for k in range(1, 7)), .8)):
            for b, i in times:
                quick = b >= CT[4]; k = on(t, b if quick else b - .7, b + (dur if quick or dur > 1 else dur + .3), .25)
                if C and k > .01: look[0].put(P(*F[i], .40), P(*(F[i] + (GOAL - F[i]) * k), .40)); look[1].put(P(*F[i], .41), P(*(F[i] + (h - F[i]) * k), .41))
    return pose
