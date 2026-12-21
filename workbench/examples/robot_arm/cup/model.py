from build123d import Align, Axis, Cylinder, Pos

from tcad import Model

# A plain porcelain cup, about 50 g: 44 mm across, 45 mm tall, 3 mm walls on a 4 mm floor.
DIAMETER, HEIGHT = 44, 45
WALL, FLOOR = 3, 4


def build() -> Model:
    model = Model()
    cup = Cylinder(DIAMETER / 2, HEIGHT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    cup -= Cylinder(DIAMETER / 2 - WALL, HEIGHT - FLOOR, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(0, 0, FLOOR))
    model.tag("bottom", cup.faces().sort_by(Axis.Z)[0])
    model.part = cup
    return model
