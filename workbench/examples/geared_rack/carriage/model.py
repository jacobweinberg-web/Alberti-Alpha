from build123d import Axis, Box, Cylinder, Pos

from tcad import Model


def collision_parts():
    foot = Pos(0, 22, 3) * Box(35, 4, 6)
    bridge = Pos(0, 0, 7) * Box(38, 11, 2)
    spine = Pos(0, 14, 7) * Box(6, 20, 2)
    bosses = [Pos(x, 0, 14.575) * Cylinder(5.5, 13.65) for x in (-13.5, 13.5)]
    return [bridge, spine, foot, *bosses]


def build() -> Model:
    model = Model()
    bridge, spine, foot, left, right = collision_parts()
    part = bridge + spine + foot + left + right
    for x in (-13.5, 13.5):
        # Nominal thread envelope. The M5 head sits flush, with the
        # shank ending 0.4 mm above the stationary plate.
        part -= Pos(x, 0, 13) * Cylinder(2.5, 18)
        part -= Pos(x, 0, 19.4) * Cylinder(4.5, 6)
    model.part = part
    faces = part.faces().filter_by(Axis.Z)
    model.tag("seat", faces.sort_by(Axis.Z)[0])
    for name, x in (("pinion", -13.5), ("wheel", 13.5)):
        model.tag(name + "_seat", next(f for f in faces if abs(f.center().Z - 16.4) < 1e-6 and f.center().X * x > 0))
    return model
