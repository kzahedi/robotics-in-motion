"""Revolute joint: turns about one axis."""
from math import cos, radians, tau
from mathutils import Matrix, Vector

def build(f):
    A = Vector((0, 0, 1.245)); f.seconds = 8
    f.done(f.cut(f.box((1.5, 1.2, .22), (0, 0, .11)), *[f.cylinder(.07, 1, (x, y, .2)) for x in (-.6, .6) for y in (-.45, .45)]), f.STILL)
    for y in (-.33, .33): f.done(f.cut(f.join(f.box((.62, .2, 1.05), (0, y, .72)), f.cylinder(.31, .2, (0, y, A.z), "y")), f.cylinder(.13, .5, (0, y, A.z), "y")), f.STILL)
    f.done(f.cylinder(.128, 1.02, A, "y"), f.PIN); [f.done(f.cylinder(.19, .06, (0, y, A.z), "y"), f.PIN) for y in (-.53, .53)]
    arm = f.done(f.cut(f.join(f.cylinder(.3, .4, A, "y"), f.box((1.75, .4, .4), (.95, 0, A.z)), f.cylinder(.3, .4, (1.85, 0, A.z), "y")), f.cylinder(.15, 1, (1.85, 0, A.z), "y")), f.MOVES); g = f.group(arm)
    f.arc((0, -.62, A.z), (1, 0, 0), (0, 0, 1), 1.12, 8, 92); f.stage((.35, 0, 1.65), 1.32)
    f.heading("Revolute|joint", "1 degree of freedom", "turns about one axis"); q = lambda t: 50 - 45 * cos(tau * t / 8); f.value("φ", "°", q, lambda t: 1)
    def pose(t): g.matrix_world = Matrix.Translation(A) @ Matrix.Rotation(-radians(q(t)), 4, "Y") @ Matrix.Translation(-A)
    return pose
