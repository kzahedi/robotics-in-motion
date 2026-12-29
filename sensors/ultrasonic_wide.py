"""The beam of an ultrasonic sensor is wide: a post at the side sends an echo too, and the sensor cannot tell from which direction. It says 60 cm, as if the post stood straight ahead."""
from math import cos, pi, radians, sin
import numpy as np
from mathutils import Matrix
from motion.light import ORANGE, ease
from motion.sound import echo
from motion.waves import BLUE, RING, RINGS, YELLOW, Sheet, line, paint, pulse, sensor

METRE, WAY = 3.6, 3.6 / 2.6; S, Z = (-1.8, 0.), .62; D = 2.16; R = .11; ANGLES, LONG, SEND, NEEDS = (0, 18, -18, 40), 5., .7, .1      # the post: distance of its front, radius, angles
BACK = 2 * D / WAY; strength = [float(echo(radians(a))) for a in ANGLES]
def ring(X, Y, p, way): r = np.hypot(X - p[0], Y - p[1]); u = way - r; n = RING * RINGS; return np.where((u > 0) & (u < n), np.sin(np.pi * np.clip(u / n, 0, 1)) * (.5 + .5 * np.cos(2 * np.pi * u / RING)), 0) / np.sqrt(np.maximum(r, .25) / .25)
def build(f):
    f.seconds = LONG * len(ANGLES); sensor(f, (S[0] - .12, 0, Z)); sheet = Sheet(f, -2., 2., -1.9, 1.9, Z); case = lambda t: min(len(ANGLES) - 1, int(t / LONG)); post = f.group(f.done(f.cylinder(R, 1.2, (0, 0, .6)), f.STILL, .012), f.done(f.cylinder(.24, .06, (0, 0, .03)), f.STILL, .012))
    m = f.material("ghost", ORANGE, 0, .5, .8); m.node_tree.nodes["Principled BSDF"].inputs["Alpha"].default_value = .35; m.surface_render_method = "BLENDED"; ghost = f.done(f.cylinder(R, 1.2, (S[0] + D + R, 0, .6)), m, .01); ghost.visible_shadow = False
    def angle(t): i = case(t); return ANGLES[i] + (ANGLES[(i + 1) % len(ANGLES)] - ANGLES[i]) * ease((t - i * LONG - 4.4) / .6)
    f.stage((0, 0, .35), 1.3, high=46, side=-66); f.heading("Wide|beam", "an echo has no direction", "a post at the side looks|as if it stood in front"); known = lambda t: SEND + BACK <= t - case(t) * LONG < 4.4; heard = lambda t: strength[case(t)] >= NEEDS; side = lambda t: ANGLES[case(t)] != 0
    line(f, "post at", lambda t: f"{angle(t):.0f}°".replace("-0°", "0°").replace("-", "\u2212"), lambda t: 1, 270); line(f, "echo", lambda t: f"{100 * strength[case(t)]:.0f} %" if known(t) else "...", lambda t: 0 if not known(t) else 1 if heard(t) else 2, 270); line(f, "sensor", lambda t: "..." if not known(t) else f"{D / METRE * 100:.0f} cm ahead" if heard(t) else "nothing", lambda t: 0 if not known(t) else 2 if side(t) else 1, 270)
    def pose(t):
        a = radians(angle(t)); q = (S[0] + (D + R) * cos(a), S[1] + (D + R) * sin(a)); post.matrix_world = Matrix.Translation((*q, 0)); ghost.hide_render = not (known(t) and heard(t) and side(t)); u = t - case(t) * LONG - SEND; k = 1 - ease((u - 3.35) / .3); L = []
        if u > 0: A = np.arctan2(sheet.Y - S[1], sheet.X - S[0]); shade = 1 - (np.abs(A - a) < R / D) * (np.hypot(sheet.X - S[0], sheet.Y - S[1]) > D + R); L.append((pulse(sheet.X, sheet.Y, S, 0., u * WAY) * shade * k, BLUE)); w = u * WAY - D; L.append((ring(sheet.X, sheet.Y, q, w + R) * (np.hypot(sheet.X - q[0], sheet.Y - q[1]) > R) * strength[case(t)] ** .5 * 1.1 * k, YELLOW)) if w > 0 else None
        paint(sheet, L)
    return pose
if __name__ == "__main__": print(strength, BACK)
