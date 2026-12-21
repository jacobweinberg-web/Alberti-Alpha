from tcad.loop_cad import part
from tcad.transmission_specs import BeltSpec


def build():
    return part(BeltSpec(**{'drive': {'no_load_rpm': 120.0, 'stall_n_mm': 30.0, 'load_n_mm': 27.0, 'efficiency': 0.9}, 'backlash_mm': 0.1, 'center_mm': 72.0, 'face_mm': 8.0, 'bore_mm': 5.0, 'kind': 'belt', 'driver_diameter_mm': 24.0, 'driven_diameter_mm': 48.0, 'thickness_mm': 2.0}), 'driver')
