"""Two more ways to measure the angle of a joint. Potentiometer: an arm slides on a track, and the voltage tells the angle; where the track is worn, the contact is lost. Hall sensor: a magnet turns above a chip that feels the magnetic field in two directions, without touching anything."""
from math import atan2, cos, degrees, pi, radians, sin, tau
import numpy as np
from mathutils import Matrix, Vector
from motion.light import BLUE, ORANGE, YELLOW, Wire, ease, glow
from motion.panel import Signal, number, row

SWAP, WORN, END = 10., 4.9, 18.6; FULL, VOLT, FIELD = 300., 5., 50.; SPOT, HALF = 150., 9.; R = .92      # degrees of the track, volts at its end, millitesla; the worn place and half its width; radius of the track
def first(t): return 30 + 235 * ease((t - .8) / 3.6) - 235 * ease((t - 5.4) / 3.8)
def second(t): return 360 * ease((t - 11.4) / 6.8) + 0.
def lost(t): return t > WORN and abs(first(t) - SPOT) < HALF
def volt(t): return 0. if lost(t) else VOLT * first(t) / FULL
def hall(t): a = radians(second(t)); return FIELD * cos(a), FIELD * sin(a)
def build(f):
    f.seconds = 20.; flat = lambda a, r, z: (r * cos(radians(120 - a)), r * sin(radians(120 - a)), z)      # degrees run clockwise from the upper left
    base = f.done(f.cylinder(1.25, .12, (0, 0, .06)), f.STILL, .03); track = Wire(f, 120, f.material("carbon", (.015, .015, .018), 0, .5), .075); track.put([flat(a, R, .14) for a in np.linspace(0, FULL, 120)]); track.o.visible_shadow = True; lit = Wire(f, 80, glow(f, BLUE, 2.2)[0], .03)
    worn = Wire(f, 12, f.material("worn", (.75, .55, .35), .2, .8), .079); worn.put([flat(a, R, .143) for a in np.linspace(SPOT - HALF, SPOT + HALF, 12)]); ends = [f.done(f.box((.16, .16, .14), flat(a, R, .17)), f.PIN, .015) for a in (-4, FULL + 4)]
    arm = f.group(f.done(f.box((R + .1, .13, .07), (R / 2, 0, .33)), f.MOVES, .015), f.done(f.cylinder(.17, .3, (0, 0, .25)), f.MOVES, .02), f.done(f.box((.1, .1, .14), (R, 0, .265)), f.PIN, .01)); spark = f.done(f.ball(.07), glow(f, ORANGE, 6)[0], 0); spark.visible_shadow = False; one = f.group(base, track.o, worn.o, lit.o, *ends); arm.parent = one; spark.parent = one
    board = f.done(f.box((2.3, 1.7, .1), (0, 0, .05)), f.material("board", (.01, .10, .07), .1, .4), .02); chip = f.done(f.box((.42, .42, .1), (0, 0, .15)), f.LINE, .012); legs = [f.done(f.box((.05, .1, .03), (x, s * .25, .115)), f.PIN, .004) for x in (-.14, -.05, .05, .14) for s in (-1, 1)]
    south = f.material("south", (.62, .64, .68), .6, .3); half = []
    for s, m in ((1, f.MOVES), (-1, south)): c = f.cylinder(.46, .2, (0, 0, .62)); half.append(f.done(f.cut(c, f.box((1.2, 1.2, .5), (-s * .6, 0, .62))), m, .01))
    magnet = f.group(*half, f.done(f.cylinder(.12, .75, (0, 0, 1.09)), f.STILL, .012)); curve = glow(f, BLUE, 1.6, .55)[0]; lines = []
    for k, (h, w) in enumerate(((.33, .62), (.42, .78))):      # field lines from one half to the other, through the chip
        for s in (1,): W = Wire(f, 40, curve, .010); W.put([(w * cos(a), 0, .52 + h * sin(a)) for a in np.linspace(0, -pi, 40)]); W.o.parent = magnet; lines.append(W)
    two = f.group(board, chip, *legs); magnet.parent = two
    f.stage((0, 0, .25), 1.02, high=46, side=-78); f.heading("Joint|angle", "a voltage or a magnet tells it", "a worn track loses contact,|a magnet touches nothing")
    part = lambda t: 0 if t < SWAP else 1; on = lambda t: .5 < t < 9.4 or 11. < t < 19.; say = lambda q: lambda t: q(t) if on(t) else "..."
    row(f, ("true angle",) * 2, (say(lambda t: number(first(t), "°")), say(lambda t: number(second(t) % 360 if second(t) < 359.9 else 360, "°"))), lambda t: int(on(t)), part, 330)
    row(f, ("voltage", "field"), (say(lambda t: f"{volt(t):.2f} V"), say(lambda t: " / ".join(number(q) for q in hall(t)) + " mT")), lambda t: 0 if not on(t) else 2 if part(t) == 0 and lost(t) else 1, part, 330)
    row(f, ("measured",) * 2, (say(lambda t: number(volt(t) / VOLT * FULL, "°")), say(lambda t: number(degrees(atan2(*hall(t)[::-1])) % 360 if second(t) < 359.9 else 360, "°"))), lambda t: 0 if not on(t) else 2 if part(t) == 0 and lost(t) else 1, part, 330)
    n = 260; A, B = Signal(f, n, BLUE, 4), Signal(f, n, YELLOW, 4)
    def pose(t):
        up1 = 1 - ease((t - 9.5) / .5) if t < 15 else ease((t - 19.5) / .5); up2 = ease((t - 10.) / .5) * (1 - ease((t - 19.) / .5))
        for g, u, h in ((one, up1, .6), (two, up2, 1.7)): g.matrix_world = Matrix.Translation((0, 0, -h * (1 - u))); [setattr(o, "hide_render", u < .001) for o in g.children_recursive if o.type != "EMPTY"]
        a = first(t); arm.matrix_local = Matrix.Rotation(radians(120 - a), 4, "Z"); lit.put([flat(q, R, .195) for q in np.linspace(0, max(a - 5, .5), 80)]); lit.o.hide_render = up1 < .999 or lost(t); worn.o.hide_render = not (WORN < t < 9.9); spark.matrix_local = Matrix.Translation(flat(a, R + .05, .2)); spark.hide_render = not lost(t)
        magnet.matrix_local = Matrix.Rotation(radians(second(t)), 4, "Z")
        T = np.linspace(t - 5, t, n); X = np.linspace(96, 560, n); i = part(t); start = .5 if i == 0 else 11.
        for s in (A, B): s.o.hide_render = not on(t)
        if i == 0: A.put(X, [1050 - 60 * (volt(q) / VOLT if q > start else volt(start) / VOLT) for q in T]); B.o.hide_render = True
        else: A.put(X, [1022 - 28 * hall(max(q, start))[0] / FIELD for q in T]); B.put(X, [1022 - 28 * hall(max(q, start))[1] / FIELD for q in T])
    return pose
