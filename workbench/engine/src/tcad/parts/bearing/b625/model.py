from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)

# ISO bore, outside diameter and width, from NSK's catalogue. Lying flat, one side at Z = 0.
BORE, OUTER, WIDTH = 5, 16, 5


def build() -> Model:
    model = Model()
    ring = Cylinder(OUTER / 2, WIDTH, align=UP) - Cylinder(BORE / 2, WIDTH, align=UP)
    bore, outer = sorted(ring.faces().filter_by(GeomType.CYLINDER), key=lambda face: face.area)
    model.tag("bore", bore)
    model.tag("outer", outer)
    model.tag("side", [face for face in ring.faces().filter_by(Axis.Z) if abs(face.center().Z - (0)) < 1e-6 and face.normal_at().Z * -1 > 0])
    model.part = ring
    return model
