from build123d import Box
from tcad import Model

def build():
    model = Model()
    model.part = Box(100, 54, 3)
    return model
