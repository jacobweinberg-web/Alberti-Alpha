import pytest
from build123d import Box, Cylinder, Part, Pos

from tcad.bore import BoreMismatch, measure
from tcad.schema import Bore


def blank():
    return Box(30, 24, 20).moved(Pos(0, 0, 10))


def cut(x, radius=4, depth=17):
    return Cylinder(radius, depth + 1).moved(Pos(x, 0, 20.5 - depth / 2))


def target(x=0, *, min_wall_mm=None):
    return Bore(piece="plate", tag="socket", center_mm=(x, 0, 20), diameter_mm=8,
                depth_mm=17, min_floor_mm=3, min_wall_mm=min_wall_mm)


def test_measures_real_wall_despite_diameter_depth_and_position_drift():
    part = blank() - cut(-7) - cut(7.1, 5, 16)
    values, wall = measure(part, target(7))
    assert wall in part.faces()
    assert values == pytest.approx({"diameter_mm": 10, "x_mm": 7.1, "y_mm": 0, "z_mm": 20,
                                    "depth_mm": 16, "floor_mm": 4})
    with pytest.raises(ValueError, match="Ambiguous"):
        measure(part, target(0.05))


def test_floor_measures_off_axis_void_even_when_centerline_has_full_thickness():
    part = blank() - cut(0) - Box(1, 1, 1).moved(Pos(2, 0, 2))
    assert measure(part, target())[0]["floor_mm"] == pytest.approx(0.5)


def test_coaxial_bottom_recess_reduces_the_floor():
    part = blank() - cut(0) - Cylinder(2, 2)
    assert measure(part, target())[0]["floor_mm"] == pytest.approx(2)


def test_touching_backing_and_side_blocks_cannot_supply_bore_material():
    plate = Box(10, 24, 18).moved(Pos(0, 0, 11)) - cut(0)
    backing = Box(10, 24, 2).moved(Pos(0, 0, 1))
    sides = [Box(4, 24, 20).moved(Pos(x, 0, 10)).solid() for x in (-7, 7)]
    part = Part([plate.solid(), backing.solid(), *sides])
    assert measure(part, target())[0]["floor_mm"] == pytest.approx(1)
    with pytest.raises(BoreMismatch, match="sidewall"):
        measure(part, target(min_wall_mm=2))


def test_sidewall_covers_full_depth_and_circumference_at_measured_radius():
    bore = target(8, min_wall_mm=2)
    part = blank() - cut(8, radius=5)
    assert measure(part, bore)[0]["wall_at_least_mm"] == 2
    # A pocket below the rim leaves the bore cylinder intact but undercuts its wall.
    pocket = Box(1, 1, 1).moved(Pos(12.5, 4.5, 7))
    assert measure(part - pocket, target(8))[0]["diameter_mm"] == 10
    with pytest.raises(BoreMismatch, match="sidewall"):
        measure(part - pocket, bore)
    with pytest.raises(BoreMismatch, match="sidewall"):
        measure(blank() - cut(8.1, radius=5), bore)


def test_refuses_through_holes_covered_openings_and_steps():
    with pytest.raises(BoreMismatch, match="Through"):
        measure(blank() - cut(0, depth=22), target())
    with pytest.raises(BoreMismatch, match="obstructs"):
        measure((blank() - cut(0)) + Box(1, 1, 1).moved(Pos(2, 0, 24)), target())
    with pytest.raises(ValueError, match="stepped"):
        measure(blank() - cut(0) - cut(0, radius=6, depth=3), target())
