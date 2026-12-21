from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)

# A disc magnet, magnetised through its thickness, lying flat with one face at Z = 0.
DIAMETER, THICKNESS = 6.35, 3.175


def build() -> Model:
    model = Model()
    magnet = Cylinder(DIAMETER / 2, THICKNESS, align=UP)
    model.tag("face", [face for face in magnet.faces().filter_by(Axis.Z) if abs(face.center().Z - (0)) < 1e-6 and face.normal_at().Z * -1 > 0])
    model.tag("edge", magnet.faces().filter_by(GeomType.CYLINDER))
    model.part = magnet
    return model
