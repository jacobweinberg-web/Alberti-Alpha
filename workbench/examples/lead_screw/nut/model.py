from tcad.screw_cad import part
from tcad.transmission_specs import ScrewSpec

def build():
    model = part(ScrewSpec(**{'drive': {'no_load_rpm': 240.0, 'stall_n_mm': 30.0, 'load_n_mm': 0.0, 'efficiency': 0.35}, 'backlash_mm': 0.1, 'kind': 'lead_screw', 'diameter_mm': 10.0, 'length_mm': 60.0, 'lead_mm': 4.0, 'travel_mm': 40.0, 'hand': 'right', 'coupling': {'joint': 'travel'}}), 'nut')
    from build123d import Axis
    model.tag("seat", model.part.faces().sort_by(Axis.Z)[0])
    return model
