import pytest
from build123d import Box, Part, Pos, SlotOverall, extrude

from tcad.bore import BoreMismatch
from tcad.schema import Slot
from tcad.slot import measure_slot


def target(axis="x"):
    return Slot(piece="plate", tag="key", center_mm=(0, 0, 5), axis=axis, width_mm=5,
                length_mm=18, depth_mm=4, min_floor_mm=3)


def test_slot_uses_actual_dimensions_and_checks_floor_under_rounded_end():
    plate = Box(40, 40, 10) - extrude(SlotOverall(20, 6, rotation=90), amount=6).moved(Pos(1, 0, 0))
    plate -= Box(1, 1, 4).moved(Pos(1, 9, -3))
    values, side = measure_slot(plate, target("y"))
    assert values == pytest.approx({"x_mm": 1, "y_mm": 0, "z_mm": 5, "length_mm": 20, "width_mm": 6,
                                    "depth_mm": 5, "floor_mm": 1})
    assert side in plate.faces() and side.center().X == pytest.approx(-2)
    with pytest.raises(BoreMismatch, match="aligned"):
        measure_slot(plate, target())


def test_slot_rejects_through_cut_obstruction_and_hidden_step():
    plate = Box(40, 40, 10)
    cutter = extrude(SlotOverall(20, 6), amount=12)
    with pytest.raises(BoreMismatch, match="Through"):
        measure_slot(plate - cutter.moved(Pos(0, 0, -6)), target())
    blind = plate - cutter
    assert measure_slot(blind, target())[1].center().Y == pytest.approx(-3)
    with pytest.raises(BoreMismatch, match="obstructs"):
        measure_slot(blind + Box(1, 1, 1).moved(Pos(7, 0, 7)), target())
    with pytest.raises(ValueError, match="stepped"):
        measure_slot(blind - extrude(SlotOverall(14, 4), amount=-2), target())


def test_touching_backing_does_not_thicken_slot_floor():
    plate = Box(40, 40, 5).moved(Pos(0, 0, 2.5))
    blind = plate - extrude(SlotOverall(18, 5), amount=6).moved(Pos(0, 0, 1))
    backing = Box(40, 40, 2).moved(Pos(0, 0, -1))
    part = Part([blind.solid(), backing.solid()])
    assert measure_slot(part, target())[0]["floor_mm"] == pytest.approx(1)
