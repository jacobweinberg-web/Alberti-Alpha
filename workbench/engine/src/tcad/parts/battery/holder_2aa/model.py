from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)

# A 2 x AA holder (Keystone 2462), drawn as its outline: 59.5 x 32.9 x 16 mm, base at Z = 0.
LENGTH, WIDTH, HEIGHT = 59.5, 32.9, 16.0


def build() -> Model:
    model = Model()
    holder = Box(LENGTH, WIDTH, HEIGHT, align=UP)
    model.tag("base", [face for face in holder.faces().filter_by(Axis.Z) if abs(face.center().Z - (0)) < 1e-6 and face.normal_at().Z * -1 > 0])
    model.part = holder
    return model
