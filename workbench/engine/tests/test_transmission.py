"""Power, geometry and evidence checks for non-gear transmissions."""
import json
import math
from pathlib import Path

import pytest
from pydantic import TypeAdapter

from tcad.cli import main
from tcad.transmission import calculate
from tcad.transmission_specs import TransmissionSpec


INPUTS = Path(__file__).resolve().parents[2] / "examples" / "transmissions"


def spec(kind, **changes):
    data = json.loads((INPUTS / f"{kind}.json").read_bytes())
    return TypeAdapter(TransmissionSpec).validate_python({**data, **changes})


def test_equal_pulleys_wrap_and_capstan_limit():
    result = calculate(spec("belt", driven_diameter_mm=24, pretension_n=5, friction_coefficient=0.2))
    assert result["belt_length_mm"] == pytest.approx(144 + 24 * math.pi)
    assert result["small_wrap_deg"] == pytest.approx(180)
    assert result["stall_pull_n"] == pytest.approx(2.5)
    assert result["tight_side_at_stall_n"] == pytest.approx(6.25)
    assert result["traction_limit_n"] == pytest.approx(10 * math.tanh(0.1 * math.pi))


def test_chain_speed_uses_tooth_count_and_recommends_even_links():
    item = spec("chain", center_mm=75.34)
    result = calculate(item)
    r, R = item.radii_mm
    assert result["ratio"] == 0.5 and abs(r / R - 0.5) > 1e-4
    assert result["recommended_links"] == 50
    assert result["suggested_center_mm"] > item.center_mm
    assert spec("chain", center_mm=result["suggested_center_mm"]).pitch_count == pytest.approx(50)
    assert result["advance_mm_per_rad"] * math.tau == pytest.approx(16 * 6.35)


def test_screw_work_and_lost_motion():
    result = calculate(spec("lead_screw"))
    assert result["stall_thrust_n"] * 4 == pytest.approx(30 * math.tau * 0.35)
    assert result["no_load_mm_s"] == 16
    assert result["backlash_deg"] == pytest.approx(9)


@pytest.mark.parametrize(("kind", "bad"), [
    ("belt", {"center_mm": 37}), ("belt", {"bore_mm": 22}),
    ("chain", {"driver_teeth": 16.5}), ("chain", {"pitch_mm": 0}),
    ("lead_screw", {"travel_mm": 59}), ("lead_screw", {"lead_mm": 0}),
    ("lead_screw", {"backlash_mm": 4}),
])
def test_impossible_layouts_are_rejected(kind, bad):
    with pytest.raises(ValueError):
        spec(kind, **bad)


def test_inadequate_belt_grip_fails_even_if_motor_is_strong(tmp_path):
    path = tmp_path / "belt.json"
    path.write_text(spec("belt", pretension_n=1, friction_coefficient=0.1).model_dump_json())
    folder = tmp_path / "layout"
    assert main(["transmission", str(path), "--out", str(folder)]) == 0
    assert main(["transmission", str(path), "--out", str(folder)]) == 2
    assert main(["build", str(folder)]) == 1
    report = json.loads((folder / "build/report.json").read_bytes())
    checks = {c["id"]: c["status"] for c in report["checks"]}
    assert checks["transmission:output_torque"] == "pass"
    assert checks["transmission:traction"] == "fail"
    assert report["verdict"] == "failed"
