from build123d import Axis

from tcad import Model, hardware


def build():
    model = Model()
    model.part = hardware.screw("M5", 16)
    model.tag("bearing", next(f for f in model.part.faces().filter_by(Axis.Z) if abs(f.center().Z) < 1e-6))
    return model
