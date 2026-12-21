from build123d import Axis, Cylinder, Pos

from tcad import Model


def build() -> Model:
    model = Model()
    hub = Cylinder(5, 6)
    disk = Cylinder(16, 3).moved(Pos(0, 0, 1.5))
    wheel = (hub + disk) - Cylinder(2.5, 8)
    for x, y in [(10, 0), (0, 10), (-10, 0), (0, -10)]:
        wheel -= Cylinder(4, 8).moved(Pos(x, y, 0))
    model.part = wheel
    model.tag("seat", model.part.faces().sort_by(Axis.Z)[0])
    return model
