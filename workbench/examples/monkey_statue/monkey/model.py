from build123d import Box, Cone, Cylinder, Pos, Rot, Sphere

from tcad import Model

PLINTH_SIZE, PLINTH_HEIGHT = 90, 20
TORSO_HEIGHT, TORSO_BOTTOM_R, TORSO_TOP_R = 45, 24, 17
HEAD_R = 16
SNOUT_R = 7
EAR_R, EAR_THICKNESS = 6, 3
ARM_R, ARM_LENGTH = 6.5, 32
HAND_R = 8
LEG_R, LEG_LENGTH = 10, 30
FOOT_R = 9
TAIL_R = 5

TOP = PLINTH_HEIGHT  # the monkey sits on the top face of the plinth
TORSO_Z = TOP + TORSO_HEIGHT / 2
HEAD_Z = TOP + TORSO_HEIGHT + HEAD_R - 2


def at(shape, x: float, y: float, z: float, rx: float = 0, ry: float = 0, rz: float = 0):
    return shape.moved(Pos(x, y, z) * Rot(rx, ry, rz))


def build() -> Model:
    model = Model()
    parts = [
        at(Box(PLINTH_SIZE, PLINTH_SIZE, PLINTH_HEIGHT), 0, 0, PLINTH_HEIGHT / 2),
        at(Cone(TORSO_BOTTOM_R, TORSO_TOP_R, TORSO_HEIGHT), 0, 0, TORSO_Z),
        at(Sphere(HEAD_R), 0, 0, HEAD_Z),
        at(Sphere(SNOUT_R), 0, -HEAD_R + 3, HEAD_Z - 4),
    ]
    for side in (-1, 1):
        parts.append(at(Cylinder(EAR_R, EAR_THICKNESS), side * HEAD_R, 2, HEAD_Z + 6, 0, 90, 0))
        hand_z = TOP + ARM_R + 1
        parts.append(at(Cylinder(ARM_R, ARM_LENGTH), side * 22, -4, hand_z + ARM_LENGTH / 2))
        parts.append(at(Sphere(HAND_R), side * 22, -6, hand_z))
        parts.append(at(Cylinder(LEG_R, LEG_LENGTH), side * 12, -LEG_LENGTH / 2 - 4, TOP + LEG_R, 90, 0, 0))
        parts.append(at(Sphere(FOOT_R), side * 12, -LEG_LENGTH - 5, TOP + FOOT_R))
    # Each segment overlaps its neighbour so the cast tail joins the torso.
    for x, y, z in ((0, 21, 24), (0, 27, 29), (0, 31, 36), (0, 32, 44), (0, 29, 52), (0, 24, 60)):
        parts.append(at(Sphere(TAIL_R), x, y, TOP + z))
    body = parts[0]
    for part in parts[1:]:
        body = body + part
    model.part = body
    return model
