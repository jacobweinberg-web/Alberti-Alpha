from build123d import Axis, Box, Cylinder, GeomType

from tcad import Model


def build() -> Model:
    model = Model()
    model.part = Box(40, 20, 10) - Cylinder(3, 15)
    ends = model.part.faces().filter_by(Axis.X).sort_by(Axis.X)
    model.tag("clamp", ends[0])
    model.tag("pull", ends[-1])
    model.tag("bore", model.part.faces().filter_by(GeomType.CYLINDER))
    return model
