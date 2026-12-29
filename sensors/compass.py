"""Magnetometer: a compass for robots. It feels the field of the Earth, but also that of the motor beside it. Twice as far from the motor, only an eighth of its field is left.
Example: 20 microtesla of the Earth along the ground (as in the middle of Europe), 15 of the motor at the first place of the sensor."""
from math import atan2, cos, degrees, pi, radians, sin
import numpy as np
from mathutils import Matrix, Vector
from motion.light import BLUE, ORANGE, Ray, ease, glow
from motion.panel import label, number, row

EARTH, MOTOR = 20., 15.; LOW, HIGH, MZ = .42, .84, .30      # microtesla; height of the sensor above the motor, before and after; height of the motor
def heading(t): return 90 * ease((t - .8) / 3.6) + 180 * ease((t - 6.6) / 4.6) + 90 * ease((t - 13.6) / 3.2)      # clockwise from north
def power(t): return ease((t - 5.4) / .5) * (1 - ease((t - 17.6) / .5))
def up(t): return LOW + (HIGH - LOW) * ease((t - 12.) / 1.) * (1 - ease((t - 18.2) / .7))
def noise(t): return MOTOR * power(t) * (LOW / up(t)) ** 3
def shown(t):
    """Where the needle points, in degrees clockwise from the true north. The field of the motor turns with the robot."""
    h = radians(heading(t) + 90); return degrees(atan2(noise(t) * sin(h), EARTH + noise(t) * cos(h)))
def build(f):
    f.seconds = 19.; north = f.straight((1.45, -.75, .03), (1.45, .85, .03), both=False, r=.03)[0]; [f.straight((x, y - .28, .025), (x, y + .28, .025), both=False, r=.012) for x, y in ((-1.25, .9), (-1.25, -.75), (.0, 1.35), (.0, -1.3))]; label(f, "N", (1.45, 1.22, .03), .38, glow(f, BLUE, 2.5)[0], -8)
    body = f.group(f.done(f.box((.78, 1.06, .16), (0, 0, .3)), f.STILL, .04), *[f.done(f.cylinder(.2, .12, (s * .46, y, .2), "x"), f.LINE, .015) for s in (-1, 1) for y in (-.32, .32)], f.done(f.box((.3, .06, .08), (0, .56, .3)), glow(f, (1, 1, 1), 1.5)[0], .01))
    core = f.material("motor", (.9, .45, .05), .3, .35); motor = f.done(f.cylinder(.17, .42, (0, 0, .46), "x"), core, .015); motor.parent = body; coil = [f.done(f.cylinder(.185, .035, (x, 0, .46), "x"), f.LINE, .006) for x in (-.14, 0, .14)]; [setattr(o, "parent", body) for o in coil]; E = core.node_tree.nodes["Principled BSDF"].inputs
    mast = [f.done(f.box((.05, .05, 1.), (s * .3, 0, -.5)), f.PIN, .008) for s in (-1, 1)]; plate = f.done(f.cylinder(.44, .05, (0, 0, 0)), f.material("dial", (.05, .06, .08), 0, .5), .012); top = f.group(plate, *mast); true, wrong = Ray(f, glow(f, BLUE, 3)[0], .022), Ray(f, glow(f, ORANGE, 4)[0], .03); tip = [f.done(f.ball(.055), glow(f, c, 4)[0], 0) for c in (BLUE, ORANGE)]; [setattr(o, "visible_shadow", False) for o in tip]
    f.stage((.05, 0, .4), 1.12, high=48, side=-82); f.heading("Compass", "the field of the Earth shows north", "motors have a field too:|keep the sensor away from them"); err = lambda t: shown(t)
    row(f, ("motor",), (lambda t: "on" if power(t) > .5 else "off",), lambda t: int(power(t) > .5), column=330); row(f, ("motor field",), (lambda t: number(noise(t), " µT", 1),), lambda t: 0 if noise(t) < .05 else 2 if noise(t) > 5 else 1, column=330)
    row(f, ("heading",), (lambda t: number(heading(t) % 360 if heading(t) < 359.5 else 0, "°"),), lambda t: 1, column=330); row(f, ("measured",), (lambda t: number(round(heading(t) - err(t)) % 360, "°"),), lambda t: 2 if abs(err(t)) > 8 else 1, column=330); row(f, ("error",), (lambda t: number(abs(err(t)), "°"),), lambda t: 2 if abs(err(t)) > 8 else 1, column=330)
    def pose(t):
        M = Matrix.Rotation(-radians(heading(t)), 4, "Z"); body.matrix_world = M; z = MZ + .16 + up(t); top.matrix_world = M @ Matrix.Translation((0, 0, z)); k = power(t); E["Emission Color"].default_value = (1., .25, .02, 1); E["Emission Strength"].default_value = 2.2 * k
        for r, a, q, l, h in ((true, 0., tip[0], .62, .05), (wrong, radians(shown(t)), tip[1], .56, .10)): d = Vector((sin(a), cos(a), 0)); c = Vector((0, 0, z + h)); r.put(c - d * .3, c + d * l); q.matrix_world = Matrix.Translation(c + d * l)
    return pose
