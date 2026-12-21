from build123d import Axis
from tcad.gears import SpurPair

def build():
    model = SpurPair(**{'driver': 18, 'driven': 36, 'module_mm': 1.0, 'face_mm': 5.0, 'bore_mm': 5.0, 'backlash_mm': 0.1}).gear(driven=False, input_deg=0)
    model.tag("bottom", model.part.faces().sort_by(Axis.Z)[0])
    return model
