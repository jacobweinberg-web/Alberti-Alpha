from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)

# An 18650 cell (Panasonic NCR18650B, largest sizes), standing on its negative end at Z = 0.
DIAMETER, LENGTH = 18.5, 65.3


def build() -> Model:
    model = Model()
    cell = Cylinder(DIAMETER / 2, LENGTH, align=UP)
    model.tag("side", cell.faces().filter_by(GeomType.CYLINDER))
    model.tag("negative_end", [face for face in cell.faces().filter_by(Axis.Z) if abs(face.center().Z - (0)) < 1e-6 and face.normal_at().Z * -1 > 0])
    model.tag("positive_end", [face for face in cell.faces().filter_by(Axis.Z) if abs(face.center().Z - (LENGTH)) < 1e-6 and face.normal_at().Z * 1 > 0])
    model.part = cell
    return model
