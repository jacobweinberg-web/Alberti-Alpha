from tcad.loop_cad import part
from tcad.transmission_specs import BeltSpec


def build():
    layout = BeltSpec(
        kind="belt", driver_diameter_mm=12, driven_diameter_mm=24, thickness_mm=1,
        center_mm=44.032470499272, face_mm=5, bore_mm=5, backlash_mm=0,
        drive=dict(no_load_rpm=120, stall_n_mm=30, load_n_mm=0, efficiency=0.9),
    )
    return part(layout, "driver")
