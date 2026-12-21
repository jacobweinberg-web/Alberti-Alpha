from build123d import Axis, Box, Cylinder, Pos, Rot
from tcad import Model


def collision_parts():
    # Tangential strips cover the collar and leave the 5 mm radius screw clear.
    return [
        Pos(18.5, 0, 2.5) * Box(25, 22, 5),
        Pos(-7, 0, 2.5) * Box(2, 22, 5),
        *[Pos(0, y, 2.5) * Box(12, 5, 5) for y in (-8.5, 8.5)],
        *[Rot(0, 0, a) * Pos(6.65, 0, 5) * Box(2.7, 4.2, 10)
          for a in range(0, 360, 30)],
    ]


def build():
    body = Pos(11.5, 0, 2.5) * Box(39, 22, 5)
    body += Pos(0, 0, 5) * Cylinder(8, 10)
    model = Model()
    model.part = body - Pos(0, 0, 5) * Cylinder(5.5, 12)
    faces = model.part.faces().filter_by(Axis.Z)
    model.tag("bottom", faces.sort_by(Axis.Z)[0])
    model.tag("deck", next(f for f in faces if abs(f.center().Z - 5) < 1e-5 and f.center().X > 0))
    return model
