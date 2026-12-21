from build123d import Axis, Box, Cone, Cylinder, Plane, Pos, Rot, Solid, Sphere, fillet

from tcad import Model

POST, SLEEVE, HOOK, LIP_Z, ARM_WIDTH = 6, 6.5, 7.2, -21.4, 5.6
KEY_IN, KEY_OUT, KEY_DEG = 14, 17, 10
WIDTH, DEPTH, HEIGHT, ROUND = 60, 40, 42, 8
VISOR_WIDTH, VISOR_HEIGHT = 51, 31
EYE_X, EYE_Z = 11, 25


def drum(r, low, high):
    return Pos(0, 0, (low + high) / 2) * Cylinder(r, high - low)


def window(w, d, h, r):
    blank = Box(w, d, h)
    return fillet(blank.edges().filter_by(Axis.Y), r)


def neck():
    key = Rot(Z=90 - KEY_DEG / 2) * Solid.make_cylinder(KEY_OUT, 9, Plane((0, 0, -3.5)), KEY_DEG)
    yield drum(12, 0, 3)
    yield drum(POST, -SLEEVE, 0.5)
    yield key - drum(KEY_IN, -5, 7)
    # Clip the arms to narrow strips so their corners can enter the bore.
    # Separate the lips so a convex hull cannot bridge from lip to journal.
    arm = drum(POST, LIP_Z, -SLEEVE + 0.5)
    hook = drum(HOOK, LIP_Z - 1.1, LIP_Z) + Pos(0, 0, LIP_Z - 2.35) * Cone(5.2, HOOK, 2.5)
    for sign in (-1, 1):
        strip = Pos(0, sign * 6.1, -16) * Box(ARM_WIDTH, 4.2, 22)
        yield arm & strip
        yield hook & strip


def dial():
    return drum(10, 29, 31.8) + drum(8, 31, 33.5) + drum(6.9, 33.4, 35.7)


def collision_parts():
    # Reuse the neck solids. Fill shallow relief on the face and ears,
    # and bound the antenna tip separately from its stem.
    parts = [
        *neck(),
        Pos(0, 0, 22.5) * window(WIDTH, DEPTH, HEIGHT, ROUND),
        Pos(0, -19.8, 22) * window(VISOR_WIDTH, 4, VISOR_HEIGHT, 7),
        Pos(0, -20.5, 37.3) * window(49, 5, 3.4, 1.6),
        Pos(0, -21, 16) * Box(16, 2, 8),
        drum(5, 42.5, 45),
        drum(1.7, 44, 49),
        drum(3.6, 46.1, 53.3),
    ]
    for side in (-1, 1):
        parts.append(Pos(side * EYE_X, -21.5, EYE_Z) * Rot(X=90) * Cylinder(6, 3))
        parts.append(Pos(0, 1, 23) * Rot(Y=side * 90) * dial())
    return parts


def build():
    model = Model()
    shell = Box(WIDTH, DEPTH, HEIGHT)
    shell = Pos(0, 0, 22.5) * fillet(shell.edges(), ROUND)
    shell += Pos(0, -19.8, 22) * window(VISOR_WIDTH, 4, VISOR_HEIGHT, 7)
    shell -= Pos(0, -22.4, 22) * window(VISOR_WIDTH - 4, 4, VISOR_HEIGHT - 4, 5)
    shell += Pos(0, -20.5, 37.3) * window(49, 5, 3.4, 1.6)
    for side in (-1, 1):
        x = side * EYE_X
        eye = Pos(x, -21, EYE_Z) * Rot(X=90) * Cylinder(6, 2.6)
        eye -= Pos(x, -22.4, EYE_Z) * Rot(X=90) * Cylinder(4.6, 1.8)
        eye += Pos(x + 1, -22, EYE_Z + 0.3) * Rot(X=90) * Cylinder(3, 2)
        eye -= Pos(x + 1.8, -23, EYE_Z + 1.3) * Sphere(1.1)
        shell += eye
        shell += Pos(side * 17, -20.6, 16) * window(5.5, 1.6, 1.8, 0.8)
        ear = dial()
        for dz in (-3.2, 0, 3.2):
            ear -= Pos(dz, 0, 35.6) * Box(1.5, 7, 2.2)
        shell += Pos(0, 1, 23) * Rot(Y=side * 90) * ear
    smile = Rot(Z=218) * Solid.make_cylinder(10, 2, Plane.XY, 104)
    smile -= drum(7.9, -1, 3)
    shell += Pos(0, -20, 22) * Rot(X=90) * smile
    shell += drum(5, 42.5, 45) + drum(1.7, 44, 49) + Pos(0, 0, 49.7) * Sphere(3.6)
    for feature in neck():
        shell += feature
    model.tag("seat", shell.faces().filter_by_position(Axis.Z, 0, 0))
    model.tag("hooks", shell.faces().filter_by_position(Axis.Z, LIP_Z, LIP_Z))
    model.part = shell
    return model
