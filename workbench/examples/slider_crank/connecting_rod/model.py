from math import cos, pi, sin

from build123d import Box, Cylinder, Polygon, Pos, Rot, extrude
from tcad import Model


def collision_parts():
    # Seven convex sectors around each bore leave both pin axes open.
    def point(radius, i):
        angle = i * pi / 21
        return (radius * cos(angle), radius * sin(angle))

    outer = [point(4.8, i) for i in range(-3, 4)]
    sector = Polygon(point(2.45, -3), *outer, point(2.45, 3), align=None)
    prism = Pos(0, 0, -2) * extrude(sector, amount=4)
    return [
        Pos(28, 0, 0) * Box(51.1, 5.5, 4),
        *[Pos(x, 0, 0) * Rot(0, 0, i * 360 / 7) * prism
          for x in (0, 56) for i in range(7)],
    ]


def build():
    beam = Pos(28, 0, 0) * Box(56, 5.5, 4)
    for x in (0, 56):
        beam += Pos(x, 0, 0) * Cylinder(4.8, 4)
        beam -= Pos(x, 0, 0) * Cylinder(2.45, 6)
    model = Model()
    model.part = beam
    return model
