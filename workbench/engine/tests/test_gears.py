import json

import pytest
from build123d import Pos, Rot

from tcad.cli import main
from tcad.gears import SpurPair
from tcad.schema import load_design


def pair(**changes):
    return SpurPair(**{**dict(driver=18, driven=36, module_mm=1, face_mm=5, bore_mm=5, backlash_mm=0.1),
                       **changes})


def test_spur_gears_mesh_at_sampled_positions_and_reject_bad_spacing():
    gears = pair()
    a, b = gears.gear().part, gears.gear(driven=True).part
    assert a.is_valid and b.is_valid
    assert len(a.solids()) == len(b.solids()) == 1
    assert a.bounding_box().size.X == pytest.approx(20, abs=1e-5)
    assert a.bounding_box().size.Z == pytest.approx(5, abs=1e-5)
    assert not a.solids()[0].is_inside((0, 0, 2))
    for degrees in (0, 5, 10, 15):
        moved = Pos(27, 0, 0) * Rot(0, 0, -degrees / 2) * b
        overlap = (Rot(0, 0, degrees) * a) & moved
        assert overlap is None or overlap.volume < 1e-7
    assert (a & (Pos(26, 0, 0) * b)).volume > 0.1


def test_gear_layout_and_operating_point(tmp_path, capsys):
    out = tmp_path / "layout"
    args = ["gears", "--driver", "18", "--driven", "36", "--module-mm", "1", "--face-mm", "5",
            "--bore-mm", "5", "--backlash-mm", "0.1", "--rpm", "120", "--torque-n-mm", "30",
            "--efficiency", "0.9", "--out", str(out)]
    assert main(args) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["output_rpm"] == -60
    assert result["output_torque_magnitude_n_mm"] == 54
    assert result["center_distance_mm"] == 27
    assert result["output_free_play_deg"] == pytest.approx(0.31831, abs=1e-5)
    assert len(load_design(out).subsystems) == 3
    assert main(args) == 2
    assert pair(driver=36, driven=18).transmission(-50, 20, 1)["output_rpm"] == 100


@pytest.mark.parametrize("change", [{"driver": 17}, {"driven": True}, {"module_mm": 0},
                                    {"face_mm": float("nan")}, {"bore_mm": 15.5}, {"backlash_mm": 1}])
def test_invalid_gear_geometry(change):
    with pytest.raises(ValueError):
        pair(**change)
