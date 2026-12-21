from build123d import Box
from tcad import Model

def build():
    model = Model()
    model.part = Box(67.0, 40.0, 3)
    return model
