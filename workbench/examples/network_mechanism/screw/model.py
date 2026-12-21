from build123d import Cylinder, Pos
from tcad.screw_cad import part
from tcad.transmission_specs import ScrewSpec


def collision_parts():
    # The declared lead drives the carriage. Cover the thread by its crest envelope.
    return [Cylinder(5, 48), Pos(0, 0, -27.5) * Cylinder(2.4, 9)]


def build():
    layout = ScrewSpec(
        kind="lead_screw", diameter_mm=10, length_mm=48, lead_mm=8, travel_mm=24,
        backlash_mm=0, drive=dict(no_load_rpm=90, stall_n_mm=3.96, load_n_mm=0, efficiency=1),
    )
    model = part(layout, "screw")
    # A reduced journal runs through the driven gear and into the plate.
    model.part += Pos(0, 0, -27.5) * Cylinder(2.4, 9)
    return model
