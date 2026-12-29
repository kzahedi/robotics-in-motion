"""Event camera: no pictures; each pixel reports on its own when it gets brighter or darker. Fast movement stays sharp where a normal camera blurs; if nothing moves, it sees nothing."""
from math import cos, pi, sin, tau
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, ORANGE, YELLOW, ease, glow, Ray
from motion.panel import Picture, number, row

N, R = 34, .95; SPOTS = ((.60, 0., .20), (.55, 2.2, .14), (.62, 4.1, .11)); STEP = .15; EVERY = .5      # pixels along one side; the disc; spots: distance from the middle, angle, size (parts of R); smallest change that counts; time from one normal picture to the next, in the film
G = np.linspace(-1.12, 1.12, N); GX, GY = np.meshgrid(G, G)
def turned(t):
    """The angle of the disc: slow, fast, still, slow. It ends where it began."""
    return tau * TURN(t)
KNOTS = ((0, .14), (4.2, .14), (5., .9), (10., .9), (10.8, 0.), (15., 0.), (15.8, .14), (17., .14)); TT = np.linspace(0, 17, 3401); V = np.interp(TT, *zip(*KNOTS)); C = np.concatenate([[0], np.cumsum((V[1:] + V[:-1]) / 2 * np.diff(TT))]); C *= round(C[-1]) / C[-1]; TURN = lambda t: np.interp(t % 17., TT, C); speed = lambda t: np.interp(t, TT, V) * C[-1] / (np.trapezoid(V, TT))
def bright(t):
    """What the pixels see at the time t: 1 white disc, .12 spots, .3 behind it."""
    a = turned(t); soft = .07; I = .3 + .7 * np.clip((1 - np.hypot(GX, GY)) / soft + .5, 0, 1)
    for d, b, r in SPOTS: q = np.hypot(GX - d * cos(a + b), GY - d * sin(a + b)); I = I + (.12 - I) * np.clip((r - q) / soft + .5, 0, 1)
    return I
def events(t, dt=.05): d = np.log(bright(t)) - np.log(bright(t - dt)); return (d > STEP).astype(int) - (d < -STEP).astype(int)
def photo(t): t0 = np.floor(t / EVERY) * EVERY; return np.mean([bright(t0 - EVERY * .8 * i / 14) for i in range(15)], 0)
def build(f):
    f.seconds = 17.; at = (.75, 0, 1.15); white, black = f.material("white", (.82, .82, .80), 0, .7), f.material("black", (.01, .01, .012), 0, .6)
    disc = f.group(f.done(f.cylinder(R, .08, axis="x"), white, .012), *[f.done(f.cylinder(r * R, .02, (-.045, -d * R * cos(b), d * R * sin(b)), "x"), black, 0) for d, b, r in SPOTS], f.done(f.cylinder(.09, .16, (-.03, 0, 0), "x"), f.MOVES, .012))
    f.done(f.box((.14, .2, 1.1), (.92, 0, .55)), f.STILL, .012); f.done(f.box((.6, 1.1, .06), (.85, 0, .03)), f.STILL, .015); K = (-1.55, 0, 1.15)
    f.done(f.box((.34, .4, .36), (K[0] - .17, 0, K[2])), f.MOVES, .03); f.done(f.cylinder(.13, .14, (K[0] + .06, 0, K[2]), "x"), f.LINE, .012); f.done(f.box((.1, .1, .95), (K[0] - .17, 0, .48)), f.STILL, .01); f.done(f.box((.6, .7, .06), (K[0] - .17, 0, .03)), f.STILL, .015)
    edge = glow(f, BLUE, 1.2, .35)[0]; [Ray(f, edge, .006).put((K[0] + .13, 0, K[2]), (at[0] - .04, y, at[2] + z)) for y, z in ((-.98, -.98), (.98, -.98), (.98, .98), (-.98, .98))]
    f.stage((-.1, 0, .85), 1.27, high=20, side=-128); f.heading("Event camera", "every pixel reports changes only", "brighter is blue, darker is orange,|and nothing else is sent"); a, b = Picture(f, N * N, 1.3), Picture(f, N * N, 1.6); px = 6.6; X = (GX.ravel() / 1.12) * (N - 1) / 2 * px; Y = (GY.ravel() / 1.12) * (N - 1) / 2 * px
    E = lambda t: events(t); count = lambda t: int(np.abs(E(t)).sum()); row(f, ("reports",), (lambda t: f"{count(t)} of {N * N}",), lambda t: 1 if count(t) else 2, column=290)
    f.word(96, 1052, "normal camera", 25, f.L["words"]); f.word(352, 1052, "event camera", 25, f.L["words"])
    def pose(t):
        disc.matrix_world = Matrix.Translation(at) @ Matrix.Rotation(-turned(t), 4, "X"); m = photo(t).ravel(); a.put(np.stack([208 + X, 905 - Y], 1), px + .3, np.repeat((m ** 2)[:, None] * .8, 3, 1)); e = E(t).ravel(); c = np.where(e[:, None] > 0, BLUE, np.where(e[:, None] < 0, ORANGE, (.012, .016, .024))); b.put(np.stack([464 + X, 905 - Y], 1), px + .3, c)
    return pose
