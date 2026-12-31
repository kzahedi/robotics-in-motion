"""The Bayes filter: a robot in a corridor with three doors finds out where it is. Belief, likelihood, Bayes' rule, prediction with the movement, update with the measurement; a wrong measurement, a model that is too sure, and the cost of the grid.
All numbers in the picture are calculated here with the functions of algorithms/bayes_by_hand.py. The times come from the spoken text in youtube/algorithms.json."""
import json, os, sys
from math import exp, pi, sin
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(ROOT, "algorithms"))
from bayes_by_hand import DOORS, IS, likelihood, predict, transition, update
from motion.corridor import FRONT, GREEN, HIGH, N, RED, TALL, WALL, YELLOW, Corridor, X
from motion.equation import BLUE, GREY, WHITE, Sheet, curtain, num
from motion.light import Dots, Wire, ease, glow
from motion.panel import Picture

TEXT = next(x for x in json.load(open(os.path.join(ROOT, "youtube/algorithms.json"))) if "bayes_filter" in x["film"])
END = TEXT["seconds"]; A = dict(zip(TEXT["beats"], TEXT["at"])); E = dict(zip(TEXT["beats"], [*TEXT["at"][1:], END])); SAID = dict(zip(TEXT["beats"], TEXT["voice"]))
def said(beat, words): t = SAID[beat]; assert words in t, (beat, words); return A[beat] + (E[beat] - A[beat] - (TEXT["pause"].get(beat, .8) if beat != "next" else 2.)) * t.index(words) / len(t)      # about when these words are spoken

# ---- the calculation
def look(b, door, **k): l = likelihood(door, **k); return b, l * b, update(b, door, **k)[0]      # before, multiplied, divided by the evidence
FLAT = np.full(N, .1); S1 = look(FLAT, True); P1 = predict(S1[2]); S2 = look(P1, True); P2 = predict(S2[2]); S3 = look(P2, False); P3 = predict(S3[2]); S4 = look(P3, True)
F1 = look(P2, True); P4 = predict(F1[2]); F2 = look(P4, True); SURE = predict(look(predict(look(FLAT, True, hit=1., false=0.)[2]), True, hit=1., false=0.)[2]); ZERO = SURE * 0
EV = [float(s[1].sum()) for s in (S1, S2, S3, S4, F1, F2)]
assert abs(EV[0] - .31) < 1e-9 and (likelihood(True, hit=1., false=0.) * SURE == 0).all() and S4[2].argmax() == 7 and F1[2].argmax() == 7 and abs(P1.sum() - 1) < 1e-9
n3 = lambda v: num(float(v), 3)

# ---- what happens when: the bars, the robot, the measurements
D = 1.5      # seconds for a drive or a step
DRIVES = [(A["matrix"] + .3, 1, P1), (A["run"] + .1, 3, P2), (A["again"] + .1, 5, P3), (A["on"] + .1, 5, P4)]
LOOKS = [(said("bayes", "This is zero point three one") - 4., said("bayes", "So each door"), S1), (said("second", "It is the same rule"), said("second", "divided by"), S2), (A["run_see"], A["run_see"] + 1.2, S3), (A["again_see"], A["again_see"] + 1.4, S4),
         (said("wrong", "but the sensor") + 1., said("wrong", "Now place seven"), F1), (A["on_see"], A["on_see"] + 1.4, F2), (said("zero", "One false alarm") + 1.4, said("zero", "The evidence is zero"), (SURE, ZERO, ZERO))]
SEES = [(said("sensor", "Its measurement"), E["sensor_numbers"], 1, 1), (said("count", "The sensor says"), E["bayes"], 1, 1), (A["second"], E["second"], 3, 1), (A["run_see"], A["again"], 5, 0), (A["again_see"], E["again_see"] - .5, 7, 1), (said("wrong", "but the sensor"), A["on"], 5, 2), (A["on_see"], E["on_see"] - .5, 7, 1), (said("zero", "One false alarm"), E["zero"] - .5, 5, 2)]
CUTS = (A["wrong"], A["zero"], A["cost"])
def belief(t):
    """Heights and places of the blue bars, how much of the numbers is seen, and how much of the bars."""
    h = FLAT if t < A["wrong"] else P2 if t < A["zero"] else SURE; at, names = np.arange(N).astype(float), 1.
    for a, b, (h0, h1, h2) in LOOKS:
        if t >= a and (a > max([c for c in CUTS if c <= t], default=0)): h = h0 + (h1 - h0) * ease((t - a) / min(1., b - a)) if t < b else h1 + (h2 - h1) * ease((t - b) / 1.)
        for c, _, new in DRIVES:
            if c <= t and c > a and c > max([q for q in CUTS if q <= t], default=0):
                if t < c + D: at = np.minimum(N - 1, np.arange(N) + 2 * ease((t - c) / D)); names = ease(1 - (t - c) / .3); h = LAST(c)
                else: old = LAST(c); m = np.array([0, 0, *old[:N - 3], max(old[N - 3:])]); u = ease((t - c - D) / 1.); h, names, at = m + (new - m) * u, u, np.arange(N).astype(float)
    return h, at, names
def LAST(c): return [s[2] for a, b, s in LOOKS if b < c][-1]
def place(t):
    x = 1. if t < A["wrong"] or t >= A["cost"] else 5.
    for c, a, _ in DRIVES:
        if c <= t and c > max([q for q in CUTS if q <= t], default=0): x = a + 2 * ease((t - c) / D)
    return x

def words(f):
    s = Sheet(f); X1, X2, dim = 96, 1010, GREY; a, e, at = A, E, said
    def chapter(k, name, first, last): s.line(X1, 112, [(f"{k}  ", BLUE), (name, WHITE)], a[first], e[last] - .1, 50, True)
    L, B, M = ("p(z | x)", YELLOW), lambda w: (w, BLUE), ("p(x′ | u, x)", GREEN); is_, dot = (" = ", WHITE), (" · ", dim)
    z = e["problem"] - .1; s.line(X1, 330, [("Bayes filter", WHITE)], 0., z, 112, True); s.line(X1, 412, [("where is the robot, when nothing is certain?", BLUE)], 0., z, 40, True)
    s.line(X1, 520, [("map:  ", dim), ("3 doors", YELLOW)], at("problem", "It has a map"), z, 40); s.line(X1, 578, [("sensor:  ", dim), ("door", YELLOW), (" or ", dim), ("no door", WHITE), (", sometimes wrong", RED)], at("problem", "Its sensor"), z, 40)
    # belief
    chapter(1, "The belief", "belief", "belief_numbers"); z = e["belief_numbers"] - .1
    s.line(X1, 215, [("x", WHITE), ("   place", dim)], at("belief", "and call"), z, 40); s.line(X1, 280, [B("p(x)"), ("   probability that the robot is at x", dim)], at("belief", "Every place"), z, 40); s.line(X1, 345, [("0 ≤ ", WHITE), B("p(x)"), (" ≤ 1", WHITE)], at("belief", "a number"), z, 40); s.line(X1, 425, [("Σ ", WHITE), B("p(x)"), (" = 1", WHITE), ("   the robot must be somewhere", dim)], at("belief", "All of them"), z, 40)
    s.line(X1, 510, [B("bel(x) = p(x)"), ("   the belief, a probability distribution", dim)], at("belief", "This list"), z, 40)
    s.line(X2, 215, [("x = 0, 1, 2 … 9", WHITE)], at("belief_numbers", "ten places"), z, 40); s.line(X2, 280, [B("p(x)"), (" = 1 / 10 = ", WHITE), B("0.1")], at("belief_numbers", "one divided"), z, 40); s.line(X2, 425, [("10 · 0.1 = 1", WHITE)], at("belief_numbers", "zero point one") + .8, z, 40); q = s.line(X2, 510, [B("bel"), is_], at("belief_numbers", "zero point one"), z, 36); s.matrix(q, 510, [["0.1"] * N], BLUE, at("belief_numbers", "zero point one"), z, 30)
    # sensor
    chapter(2, "The sensor model", "sensor", "sensor_numbers"); z = e["sensor_numbers"] - .1
    s.line(X1, 215, [("z", YELLOW), ("   measurement: door or no door", dim)], at("sensor", "Its measurement"), z, 40); s.line(X1, 310, [L], at("sensor", "We write"), z, 60, True); s.line(X1, 370, [("probability of z, if the robot is at x", WHITE)], at("sensor", "the probability"), z, 36); s.line(X1, 450, [("a conditional probability: the ", dim), ("likelihood", YELLOW)], at("sensor", "This is a"), z, 36)
    b1, b2 = at("sensor_numbers", "in front of a door"), at("sensor_numbers", "In front of a wall"); s.line(1420, 215, [("at a door", dim)], b1, z, 34); s.line(1640, 215, [("at a wall", dim)], b2, z, 34)
    for i, (w, u, v) in enumerate((("p(door | x)", "0.8", "0.1"), ("p(no door | x)", "0.2", "0.9"))): s.line(X2, 290 + 75 * i, [(w, YELLOW if i == 0 else WHITE)], b1, z, 40); s.line(1460, 290 + 75 * i, [(u, YELLOW if i == 0 else WHITE)], at("sensor_numbers", "zero point eight") + i, z, 40); s.line(1680, 290 + 75 * i, [(v, RED if i == 0 else WHITE)], at("sensor_numbers", "zero point one") + i, z, 40)
    s.line(X2, 450, [("each column gives 1", dim)], at("sensor_numbers", "zero point one") + 1.6, z, 34)
    # Bayes' rule
    chapter(3, "Bayes' rule", "rule", "bayes"); z = e["count"] - .1; b = at("rule", "Both ways"); s.line(X1, 215, [B("p(x"), (" | ", WHITE), ("z)", BLUE), is_, ("?", WHITE)], at("rule", "where is"), b + 2.6, 44)
    s.line(X1, 215, [("p(x, z)", WHITE), is_, L, dot, B("p(x)")], b + 3., z, 40); s.line(X1, 275, [("p(x, z)", WHITE), is_, B("p(x | z)"), dot, ("p(z)", WHITE)], b + 4.2, z, 40); b = at("rule", "Divide by")
    s.line(X1, 385, [B("p(x | z)"), is_, L, dot, B("p(x)"), (" / ", WHITE), ("p(z)", WHITE)], b + .4, z, 52, True); s.line(X1, 455, [B("posterior"), is_, ("likelihood", YELLOW), dot, B("prior"), (" / ", WHITE), ("evidence", WHITE)], at("rule", "The posterior"), z, 40)
    s.line(X2, 215, [("100 robots, 10 at each place", WHITE)], at("count", "Imagine"), z, 38); s.line(X2, 290, [("say “door”", YELLOW), (" at the 3 doors:   3 · 8 = 24", dim)], at("count", "In front of a door"), z, 38); s.line(X2, 345, [("say “door”", YELLOW), (" at the 7 walls:    7 · 1 = 7", dim)], at("count", "In front of a wall"), z, 38); s.line(X2, 420, [("left:  24 + 7 = 31", YELLOW)], at("count", "Thirty-one"), z, 38); s.line(X2, 495, [("at place 1:  ", dim), ("8 / 31 = ", YELLOW), B("0.258")], at("count", "and eight of them"), z, 40)
    b, z = a["bayes"], e["bayes"] - .1; s.line(X1, 215, [B("p(x | z)"), is_, L, dot, B("p(x)"), (" / ", WHITE), ("p(z)", WHITE)], b + .1, z, 48, True); s.line(X1, 320, [("p(z)", WHITE), is_, ("Σ ", WHITE), L, dot, B("p(x)"), ("   sum over all places", dim)], at("bayes", "The evidence is"), z, 38)
    s.line(X1, 385, [("       = 3 · ", WHITE), ("0.8", YELLOW), dot, B("0.1"), (" + 7 · ", WHITE), ("0.1", YELLOW), dot, B("0.1")], at("bayes", "three doors"), z, 38); s.line(X1, 445, [("       = 0.24 + 0.07 = 0.31", WHITE)], at("bayes", "This is zero point three one"), z, 38)
    for x, w, l, k, r in ((0, "at a door", "0.8", "So each door", S1[2][1]), (1, "at a wall", "0.1", "Each wall", S1[2][0])): y = 320 + 125 * x; k = at("bayes", k); s.line(X2, y, [(w + ":", dim)], k, z, 36); s.line(1190, y, [(l, YELLOW), dot, B("0.1"), (" / 0.31", WHITE)], k + .4, z, 38); s.line(1190, y + 55, [(f"= {float(l) * .1:.2f} / 0.31 = ", WHITE), B(n3(r))], k + 1.4, z, 38)
    # movement
    chapter(4, "Drive: predict", "motion", "matrix"); z = e["motion_numbers"] - .1; s.line(X1, 215, [("u", GREEN), ("   movement", dim)], at("motion", "so the movement"), z, 40); s.line(X1, 290, [M], at("motion", "We need"), z, 48, True); s.line(X1, 345, [("probability of the new place x′, from the old place x", dim)], at("motion", "given the movement"), z, 34)
    s.line(X1, 440, [B("bel⁻(x′)"), is_, ("Σ ", WHITE), M, dot, B("bel(x)")], at("motion", "For the new belief"), z, 46, True); s.line(X1, 500, [("sum over all old places x;   ⁻ : before the measurement", dim)], at("motion", "add up"), z, 32)
    s.line(X2, 215, [("u", GREEN), (" = 2 places", WHITE)], at("motion_numbers", "the robot wants"), z, 38)
    for i, (w, p, k) in enumerate((("moves 2", "0.8", "With zero point eight"), ("moves 1", "0.1", "With zero point one"), ("moves 3", "0.1", "it moves three"))): s.line(X2 + 270 * i, 280, [(w + ":  ", dim), (p, GREEN)], at("motion_numbers", k), z, 36)
    s.line(X2, 375, [B("bel⁻(3)"), is_], at("motion_numbers", "How can"), z, 38); x = 1185
    for i, (p, o, k) in enumerate((("0.8", 1, "From place one"), ("0.1", 2, "from place two"), ("0.1", 0, "or from place zero"))): k = at("motion_numbers", k); x0 = x; x = s.line(x, 375, [(" + ", WHITE)] * (i > 0) + [(p, GREEN), dot, B(n3(S1[2][o]))], k, z, 38); s.line(x0 + (45 if i else 10), 425, [(f"from place {o}", dim)], k, z, 28)
    s.line(1185, 500, [("= ", WHITE), B(n3(P1[3]))], at("motion_numbers", "Together"), z, 44, True)
    b, z = a["matrix"], e["matrix"] - .1; T = transition(); y = 205; s.line(620, 112, [B("bel⁻"), is_, ("T", GREEN), dot, B("bel")], b, z, 44, True); v = s.line(X1, 395, [B("bel⁻"), is_], b + .4, z, 38); v = s.matrix(v, y, [[n3(q) if q else "0"] for q in P1], BLUE, b + .4, z, 25, lambda i, j: b + 2.6 + .1 * i); v = s.line(v + 14, 395, [("= ", WHITE)], b + .4, z, 38); v = s.matrix(v, y, [[f"{q:.1f}" if q else "0" for q in r] for r in T], lambda i, j: GREEN if T[i, j] else GREY, b + .4, z, 25); v = s.line(v + 14, 395, [("· ", WHITE)], b + .4, z, 38); v = s.matrix(v, y, [[n3(q)] for q in S1[2]], BLUE, b + .4, z, 25)
    for i, (w, c, k) in enumerate((("column:", WHITE, "Each column"), ("the old place", dim, "Each column"), ("row:", WHITE, "and says where"), ("the new place", dim, "and says where"))): s.line(v + 50, 300 + 50 * i + 40 * (i > 1), [(w, c)], at("matrix", k), z, 34)
    # update
    chapter(5, "Measure: update", "second", "second"); z = e["second"] - .1; b = at("second", "It is the same"); s.line(X1, 215, [B("bel(x)"), is_, L, dot, B("bel⁻(x)"), (" / ", WHITE), ("p(z)", WHITE)], b, z, 48, True); s.line(X1, 310, [("p(z)", WHITE), is_, ("Σ ", WHITE), L, dot, B("bel⁻(x)")], b + 1.6, z, 38)
    s.line(X1, 370, [("       = ", WHITE), ("0.8", YELLOW), (" · (", WHITE), B(" + ".join(n3(P1[i]) for i in DOORS)), (") + ", WHITE), ("0.1", YELLOW), dot, B(n3(P1[~IS].sum()))], b + 3., z, 34); s.line(X1, 425, [("       = ", WHITE), (n3(EV[1]), WHITE)], b + 4., z, 36)
    b = at("second", "For place three"); s.line(X2, 310, [B("bel(3)"), is_, ("0.8", YELLOW), dot, B(n3(P1[3])), (" / " + n3(EV[1]), WHITE)], b + .8, z, 40); s.line(X2, 375, [("            = ", WHITE), B(n3(S2[2][3]))], at("second", "This is zero point six"), z, 44, True)
    chapter(6, "The Bayes filter", "loop", "again_see"); z = e["again_see"] - .1; b = at("loop", "Predict"); s.line(X1, 215, [("predict", GREEN)], b, z, 42, True); s.line(320, 215, [B("bel⁻(x′)"), is_, ("Σ ", WHITE), M, dot, B("bel(x)")], b, z, 42); s.line(1130, 215, [("wider", dim)], at("loop", "the belief gets wider"), z, 38)
    b = at("loop", "Update"); s.line(X1, 290, [("update", YELLOW)], b, z, 42, True); s.line(320, 290, [B("bel(x)"), is_, L, dot, B("bel⁻(x)"), (" / ", WHITE), ("p(z)", WHITE)], b, z, 42); s.line(1130, 290, [("sharper", dim)], at("loop", "the belief gets sharper"), z, 38)
    s.line(X1, 385, [("Markov assumption:  ", WHITE), ("x contains everything that matters for the next step", dim)], at("loop", "This is the Markov"), e["loop"] - .1, 36)
    for i, (w, c, k, q, r) in enumerate((("no door", WHITE, ("run_see", "with zero point five three"), 5, S3[2][5]), ("door", YELLOW, ("again_see", "Now place seven"), 7, S4[2][7]))): k = at(*k); s.line(X1, 385 + 60 * i, [("drive 2", GREEN), (",  ", dim), (w, c), (":", dim)], k - 1.2, z, 38); s.line(440, 385 + 60 * i, [(f"place {q}:  ", dim), B(n3(r))], k, z, 38)
    # failures
    chapter(7, "When the sensor is wrong", "wrong", "on_see"); z = e["on_see"] - .1; s.line(X1, 215, [("robot at place 5, a wall;   sensor: ", dim), ("door", RED)], at("wrong", "The robot is"), z, 40); b = at("wrong", "Now place seven"); s.line(X1, 290, [B("bel(x)"), is_, L, dot, B("bel⁻(x)"), (" / ", WHITE), ("p(z)", WHITE)], at("wrong", "in front of a wall"), z, 40)
    for i, (q, l, c, k) in enumerate(((7, "0.8", RED, b), (5, "0.1", GREEN, at("wrong", "But place five")))): s.line(X1, 365 + 60 * i, [(f"bel({q})", BLUE), is_, (l, YELLOW), dot, B(n3(P2[q])), (f" / {num(EV[4], 4)} = ", WHITE), (n3(F1[2][q]), c)], k, z, 38)
    b = a["on"]; s.line(X2, 365, [("drive 2", GREEN), (",  ", dim), ("door", YELLOW), (":", dim)], b, z, 38); s.line(X2, 425, [("bel(7)", BLUE), is_, ("0.8", YELLOW), dot, B(n3(P4[7])), (f" / {n3(EV[5])} = ", WHITE), (n3(F2[2][7]), GREEN)], at("on_see", "The right place"), z, 38)
    chapter(8, "Where it fails", "zero", "cost"); z = e["zero"] - .1; s.line(X1, 215, [("model:  ", dim), ("p(door | wall) = 0", RED)], at("zero", "Then the likelihood"), z, 42); b = at("zero", "One false alarm"); s.line(X1, 290, [B("bel(x)"), is_, L, dot, B("bel⁻(x)"), (" / ", WHITE), ("p(z)", WHITE)], a["zero"] + .6, z, 40)
    s.line(X1, 385, [("p(z)", WHITE), is_, ("Σ ", WHITE), L, dot, B("bel⁻(x)")], b + .4, z, 38); s.line(620, 385, [("=  ", WHITE), ("0", RED), dot, B("0.1"), (" + ", WHITE), ("0", RED), dot, B("0.8"), (" + ", WHITE), ("0", RED), dot, B("0.1"), (" = ", WHITE), ("0", RED)], at("zero", "and every place"), z, 38)
    s.line(X1, 460, [B("bel(x)"), (" = 0 / 0", RED), ("   the belief is lost", dim)], at("zero", "and nobody"), z, 42); s.line(X1, 545, [("never use 0 for something that can happen", WHITE)], at("zero", "So never"), z, 38)
    z = e["cost"] - .1; s.line(X1, 215, [("one number for every place", WHITE)], a["cost"] + .8, z, 40); s.line(X1, 300, [("this corridor:   ", dim), B("10")], at("cost", "Here, these"), z, 40); s.line(X1, 385, [("a room, 10 m x 10 m, cells of 10 cm:", dim)], at("cost", "In a room"), z, 36); s.line(X1, 440, [("100 · 100 = ", WHITE), B("10 000")], at("cost", "with cells"), z, 40)
    s.line(X1, 520, [("times 360 directions:", dim)], at("cost", "and three hundred"), z, 36); s.line(X1, 575, [("100 · 100 · 360 = ", WHITE), ("3 600 000", RED)], at("cost", "there are"), z, 40)
    b, z = a["next"], END - .3; s.line(X1, 112, [("Only two numbers?", WHITE)], b, z, 50, True); s.line(X1, 215, [("mean ", dim), ("μ", BLUE), ("   variance ", dim), ("σ²", BLUE)], at("next", "a mean"), z, 42); s.line(X1, 300, [("next:  ", dim), B("Kalman filter")], at("next", "This is"), z, 44)

def build(f):
    f.seconds = END; s = Corridor(f); words(f); close = curtain(f); robot, blue, yellow = s.robot(), s.bars(BLUE), s.bars(YELLOW); sees = [s.frame(c) for c in (WHITE, YELLOW, RED)]; says = [s.tag(w, (0, 0, 0), .16, c) for w, c in (("no door", WHITE), ("door", YELLOW), ("door", RED))]
    # one hundred robots: the first ones of every place say "door"
    P = np.array([(X(i) + ((k % 2) - .5) * .17, WALL, HIGH + .10 + .155 * (k // 2)) for i in range(N) for k in range(10)]); YES = np.array([k < (8 if IS[i] else 1) for i in range(N) for k in range(10)]); all_, yes = Dots(f, 100, glow(f, BLUE, 1.2)[0], .058, 2), Dots(f, 100, glow(f, YELLOW, 1.4)[0], .058, 2)
    # how to get to place 3
    green = glow(f, GREEN, 1.8)[0]; ways = [(Wire(f, 40, green, .012), s.tag(w, (0, 0, 0), .115, GREEN), o, said("motion_numbers", k)) for o, w, k in ((1, "0.8", "From place one"), (2, "0.1", "from place two"), (0, "0.1", "or from place zero"))]
    # the room and the bell curve
    M = 100; G = np.array([(1130 + 4.8 * i, 170 + 4.8 * j) for j in range(M) for i in range(M)], float); room = Picture(f, M * M, 1.2); bell = Wire(f, 120, glow(f, BLUE, 1.8)[0], .014); mean = Wire(f, 2, glow(f, WHITE, 1.4)[0], .008); mu, sigma = s.tag("μ", (0, 0, 0), .16, WHITE), s.tag("σ", (0, 0, 0), .16, BLUE); width = Wire(f, 2, glow(f, BLUE, 1.4)[0], .008)
    on = lambda t, a, b, d=.5: ease((t - a) / d) * ease((b - t) / d)
    def pose(t):
        close(max(ease(1 - abs(t - c) / .45) for c in CUTS)); x = place(t); robot(x)
        # belief: first with letters, then with numbers
        h, at, names = belief(t); seen = max(on(t, said("belief", "Every place"), A["sensor"] + .4), on(t, A["bayes"], A["cost"])); letters = t < A["belief_numbers"] + .2
        if t < A["sensor"] + .5: names = ease(abs(t - A["belief_numbers"] - .2 - 0.) / .3) if t < said("belief_numbers", "one divided") - .35 and letters else 0. if t < said("belief_numbers", "one divided") else ease((t - said("belief_numbers", "one divided")) / .4)
        lost = t > said("zero", "One false alarm") + 2.2 and t < A["cost"]; blue(h, at, names, [f"p({i})" for i in range(N)] if letters else ["0"] * N if lost else None, seen)
        # likelihood
        d, w = ease((t - said("sensor_numbers", "in front of a door")) / 1.), ease((t - said("sensor_numbers", "In front of a wall")) / 1.); yellow(np.where(IS, .8 * d, .1 * w), names=1., words=["0.8" if q else "0.1" for q in IS], seen=on(t, said("sensor_numbers", "in front of a door"), A["count"] + .4)) if w > 0 or t < A["sensor_numbers"] else yellow(np.where(IS, .8 * d, 0), names=1., words=["0.8" if q else "" for q in IS], seen=on(t, said("sensor_numbers", "in front of a door"), A["count"]))
        # what the sensor says
        k = [0., 0., 0.]
        for a, b, p, c in SEES:
            q = on(t, a, b, .35)
            if q > .01: k[c] = q; sees[c](p, q * (1 + .02 * sin(4 * t))); says[c].location = (float(X(p + 1)), WALL - .1, .46); says[c].scale = (q, q, q)
        for c in range(3):
            says[c].hide_render = k[c] < .02
            if k[c] < .01: sees[c](0, 0)
        # one hundred robots
        a, b = said("count", "Imagine"), A["bayes"] + .2; i = np.repeat(np.arange(N), 10); come = np.array([on(t, a + .12 * q, b) for q in range(N)])[i]; hit = np.where(IS[i], ease((t - said("count", "In front of a door") - 1.) / .6), ease((t - said("count", "In front of a wall") - .8) / .6)); out = ease((t - said("count", "All others")) / .8)
        all_.put(P, come * (1 - hit * YES) * (1 - out)); yes.put(P, come * hit * YES)
        # the ways to place 3
        for wire, tag, o, b in ways:
            k = on(t, b, A["matrix"] + .2, .7); tag.hide_render = k < .02
            if k < .01: wire.hide(); continue
            p, q = float(X(o)), float(X(3)); high = .10 + .07 * (3 - o); foot = HIGH + S1[2][o] * TALL + .24; u = np.linspace(1 - ease((A["matrix"] + .2 - t) / .7), ease((t - b) / 1.2) or .01, 40); wire.put(np.stack([p + (q - p) * u, 0 * u + WALL - .02, foot + (HIGH + S1[2][3] * TALL + .24 - foot) * u + 4 * high * u * (1 - u) * .8], -1)); tag.scale = (k, k, k); tag.location = (p + (q - p) * .3, WALL - .06, foot + (HIGH + S1[2][3] * TALL + .24 - foot) * .3 + high * .672 + .11)
        # the room
        k = on(t, said("cost", "In a room"), E["cost"]); c = np.array([1370 + 90 * sin(.5 * (t - A["cost"])), 410 + 70 * sin(.8 * (t - A["cost"]))]); v = np.exp(-((G - c) ** 2).sum(1) / (2 * 55 ** 2))[:, None]; room.put(G, 3.9 * k, np.array([.03, .045, .06]) + v * np.array(BLUE))
        # mean and variance
        k = on(t, said("next", "with only two"), END - .3); u = np.linspace(-1, 1, 120) * 2.0 * ease(2 * k); mu.hide_render = sigma.hide_render = k < .02
        if k < .01: bell.hide(); mean.hide(); width.hide()
        else: z = lambda q: HIGH + .03 + .9 * k * np.exp(-q * q / (2 * .5 ** 2)); bell.put(np.stack([u, 0 * u + WALL, z(u)], -1)); mean.put([(0, WALL, HIGH), (0, WALL, float(z(0.)))]); width.put([(0, WALL, float(z(.5))), (.5 * k, WALL, float(z(.5)))]); mu.scale = sigma.scale = (k, k, k); mu.location = (0, WALL - .05, HIGH + .9 * k + .18); sigma.location = (.25, WALL - .05, float(z(.5)) + .10)
    return pose
