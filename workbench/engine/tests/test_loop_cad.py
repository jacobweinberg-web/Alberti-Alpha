"""Geometry checks independent of drive calculations and viewer animation."""

import math

import pytest
from build123d import GeomType, Pos

from tcad.loop_cad import part
from tcad.transmission_specs import BeltSpec, ChainSpec


DRIVE = dict(no_load_rpm=120, stall_n_mm=30, load_n_mm=27, efficiency=0.9)


@pytest.mark.parametrize("diameters", [(24, 48), (48, 24), (24, 24)])
def test_open_belt_follows_external_tangents_between_flanged_pulleys(diameters):
    d, D = diameters
    spec = BeltSpec(kind="belt", driver_diameter_mm=d, driven_diameter_mm=D, thickness_mm=2,
                    center_mm=72, face_mm=8, bore_mm=5, backlash_mm=0.1, drive=DRIVE)
    belt = part(spec, "belt").part
    assert belt.is_valid and len(belt.solids()) == 1
    delta = abs(D - d) / 2
    length = (2 * math.sqrt(spec.center_mm ** 2 - delta ** 2) + math.pi * (D + d) / 2
              + 2 * delta * math.asin(delta / spec.center_mm))
    assert belt.volume == pytest.approx(length * spec.thickness_mm * belt.bounding_box().size.Z)
    for side, name in ((-1, "driver"), (1, "driven")):
        wheel = part(spec, name).part
        x = side * spec.center_mm / 2
        overlap = belt & (Pos(x, 0, 0) * wheel)
        assert overlap is None or overlap.volume < 1e-7
        # A small outward error must put the pulley into the belt.
        assert (belt & (Pos(x + side * 0.1, 0, 0) * wheel)).volume > 0.1


def test_chain_proxy_marks_each_pitch_and_clears_both_sprockets():
    spec = ChainSpec(kind="chain", driver_teeth=16, driven_teeth=32, pitch_mm=6.35,
                     center_mm=74.44381997427648, face_mm=6, bore_mm=5, backlash_mm=0.1, drive=DRIVE)
    chain = part(spec, "chain").part
    assert chain.is_valid and len(chain.solids()) == 1
    assert len([e for e in chain.edges() if e.geom_type == GeomType.CIRCLE
                and abs(e.radius - spec.pitch_mm * 0.12) < 1e-6]) == 2 * spec.links
    for i, name in enumerate(("driver", "driven")):
        wheel = part(spec, name).part
        assert wheel.is_valid and len(wheel.solids()) == 1
        tips = [e for e in wheel.edges() if e.geom_type == GeomType.CIRCLE
                and abs(e.radius - spec.radii_mm[i] - 0.20 * spec.pitch_mm) < 1e-6]
        assert len(tips) == 2 * (spec.driver_teeth, spec.driven_teeth)[i]
        assert chain.bounding_box().min.Z == pytest.approx(wheel.bounding_box().max.Z)
