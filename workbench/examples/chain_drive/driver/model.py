from tcad.loop_cad import part
from tcad.transmission_specs import ChainSpec


def build():
    return part(ChainSpec(**{'drive': {'no_load_rpm': 120.0, 'stall_n_mm': 30.0, 'load_n_mm': 27.0, 'efficiency': 0.9}, 'backlash_mm': 0.1, 'center_mm': 74.44381997427648, 'face_mm': 6.0, 'bore_mm': 5.0, 'kind': 'chain', 'driver_teeth': 16, 'driven_teeth': 32, 'pitch_mm': 6.35}), 'driver')
