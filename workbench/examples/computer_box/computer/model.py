from build123d import Align, Axis, Box

from tcad import Model


def build() -> Model:
    model = Model()
    housing = Box(90, 60, 20, align=(Align.CENTER, Align.CENTER, Align.MIN))
    model.tag("top", housing.faces().sort_by(Axis.Z)[-1])
    model.part = housing
    return model
