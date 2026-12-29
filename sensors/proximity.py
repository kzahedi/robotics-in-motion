"""Bumper and infrared proximity sensor: a switch feels the wall when the robot touches it; infrared light sees it before. How much light comes back depends on the distance, but also on the colour: a black wall seems far away, and the robot runs into it."""
from math import pi
import numpy as np
from mathutils import Matrix
from motion.light import BLUE, ORANGE, RED, Dots, Ray, ease, glow
from motion.panel import number, row

WALL, START, REACH = 1.75, -1.45, .56; LONG = 7.; CM = 40.      # place of the wall, of the robot, from its middle to the bumper; seconds of one case; one unit is 40 cm
WHITE, BLACK = .85, .04; NEAR, BRAKE, REF = 12., 4., 12.      # share of the light that a wall sends back; the robot wants to stop 12 cm before the wall and needs 4 cm to brake: it brakes when it believes the wall is 16 cm away, in front of the black one that is too late; the brightness 1 belongs to a white wall there
CASES = ("bumper", "infrared", "infrared"); TOUCH = WALL - REACH; STOP = (TOUCH, TOUCH - NEAR / CM, TOUCH); GO, SPEED = .8, .85
def x(t):
    i, u = int(t / LONG) % 3, t % LONG; d = STOP[i] - START; T = d / SPEED; p = min(d, max(0, u - GO) * SPEED); return START + p * (1 - ease((u - 5.7) / 1.1)) - (.06 * np.exp(-((u - GO - T) - .18) ** 2 / .012) if i != 1 and u > GO + T else 0.)
def gap(t): return max(0., (TOUCH - x(t)) * CM)
def share(t): return (WHITE, WHITE, BLACK)[int(t / LONG) % 3]
def light(t): return share(t) / WHITE * (REF / max(gap(t), 1.)) ** 2      # compared with a white wall 12 cm away; model: falls with the square of the distance
def believed(t): return REF / np.sqrt(light(t))
def build(f):
    f.seconds = 3 * LONG; case = lambda t: int(t / LONG) % 3; u = lambda t: t % LONG; m = f.material("wall", (.8, .8, .78), 0, .8); col = m.node_tree.nodes["Principled BSDF"].inputs["Base Color"]
    f.done(f.box((.14, 2.2, 1.15), (WALL + .07, 0, .575)), m, .015); f.done(f.box((.5, 2.2, .06), (WALL + .14, 0, .03)), f.STILL, .015)
    body = f.group(f.done(f.box((.8, .66, .26), (0, 0, .27)), f.MOVES, .05), f.done(f.box((.42, .44, .12), (-.08, 0, .46)), f.STILL, .03), *[f.done(f.cylinder(.17, .1, (a, b, .17), "y"), f.LINE, .015) for a in (-.25, .25) for b in (-.4, .4)]); bump = f.group(f.done(f.box((.06, .8, .16), (.53, 0, .25)), f.PIN, .02), *[f.done(f.cylinder(.03, .12, (.44, s * .22, .25), "x"), f.STILL, 0) for s in (-1, 1)])
    eye = f.group(f.done(f.box((.1, .3, .12), (.18, 0, .46)), f.LINE, .012), *[f.done(f.cylinder(.04, .03, (.24, s * .07, .46), "x"), glow(f, RED, 1.5 if s > 0 else .2)[0], 0) for s in (-1, 1)]); eye.parent = body; lamp = f.done(f.cylinder(.06, .05, (-.08, 0, .545)), f.material("lamp", (.02, .02, .02), 0, .4), .008); lamp.parent = body; L = lamp.data.materials[0].node_tree.nodes["Principled BSDF"].inputs
    rays = [Ray(f, glow(f, RED, 2.5, .6)[0], .010) for _ in range(5)]; back = [Ray(f, *glow(f, BLUE, 2.5, .6)[:1], .010) for _ in range(5)]
    f.stage((.1, 0, .42), 1.22, high=36, side=-99); f.heading("Touch and|infrared", "feel the wall, or see it before", "infrared light comes back:|little light seems far away")
    hit = lambda t: gap(t) < .3; on = lambda t: case(t) > 0 and u(t) < 5.7 and True; false = lambda t: case(t) == 2
    row(f, ("sensor",), (lambda t: CASES[case(t)],), lambda t: 1, column=310); row(f, ("distance",), (lambda t: number(gap(t), " cm"),), lambda t: 1, column=310); row(f, ("light",), (lambda t: ("> 100 %" if light(t) > 1.05 else number(100 * light(t), " %", 0 if light(t) > .1 else 1)) if on(t) else "...",), lambda t: 0 if not on(t) else 1 + false(t), column=310)
    row(f, ("measured",), (lambda t: ("contact!" if hit(t) else "no contact") if case(t) == 0 and u(t) < 5.7 else "contact!" if hit(t) else number(believed(t), " cm") if believed(t) < 200 else "> 2 m" if on(t) else "...",), lambda t: 0 if u(t) >= 5.7 else 1 if case(t) < 2 else 2, column=310)
    def pose(t):
        i, v = case(t), u(t); body.matrix_world = Matrix.Translation((x(t), 0, 0)); push = max(0., x(t) - TOUCH + .03) if i != 1 else 0; h = hit(t); bump.matrix_world = Matrix.Translation((x(t) - (.05 if h else 0), 0, 0)); L["Emission Color"].default_value = (*(ORANGE if i == 2 and h else BLUE), 1); L["Emission Strength"].default_value = 5. if h or (i == 1 and gap(t) < NEAR + .5) else 0
        w = 1. if i < 2 else 1 - ease((v) / .5) * (1 - ease((v - 6.4) / .5)); w = w if i < 2 else w; col.default_value = (*(.012 + .79 * w,) * 3, 1); a = np.array((x(t) + .26, .07, .46)); b = np.array((x(t) + .26, -.07, .46))
        for k, (r, q) in enumerate(zip(rays, back)):
            if on(t) or (i > 0 and .3 < v < 5.7): p = np.array((WALL - .01, (k - 2) * .13, .46 + (.05 if k % 2 else -.03))); r.put(a, p); n = min(1., light(t) * 1.) ; q.r = .0025 + .012 * np.sqrt(n); q.put(p, b)
            else: r.hide(); q.hide()
    return pose
