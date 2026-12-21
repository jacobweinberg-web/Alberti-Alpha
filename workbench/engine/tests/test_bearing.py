import shutil
from pathlib import Path

import pytest
import yaml
from pydantic import ValidationError

from tcad.lift import _document
from tcad.pipeline import run
from tcad.schema import Bearing, Subsystem

BEARING = dict(radius_mm=3, friction_coefficient=0.15, radial_clearance_mm=0.02, span_mm=12, overhang_mm=0)


@pytest.mark.parametrize("field,value", [
    ("radius_mm", 0), ("span_mm", 0), ("radial_clearance_mm", 3), ("radial_clearance_mm", -0.1),
    ("friction_coefficient", -1), ("overhang_mm", float("inf")), ("friction_coefficient", True),
])
def test_invalid_bearing(field, value):
    with pytest.raises(ValidationError, match=field):
        Bearing.model_validate({**BEARING, field: value})


@pytest.mark.parametrize("value", [-0.1, float("nan"), True])
def test_invalid_surface_friction(value):
    with pytest.raises(ValidationError, match="surface_friction"):
        Subsystem.model_validate(dict(schema="tcad/subsystem@0", id="test", name="Test", surface_friction=value))


def test_robot_arm_exports_only_declared_bearing_and_surface_friction(tmp_path):
    arm = shutil.copytree(Path(__file__).parents[2] / "examples" / "robot_arm", tmp_path / "arm",
                          ignore=shutil.ignore_patterns("build", ".history", "__pycache__"))
    path = arm / "design.yaml"
    design = yaml.safe_load(path.read_text(encoding="utf-8"))
    shoulder = next(c for c in design["connections"] if c["id"] == "shoulder")
    shoulder["hinge"]["bearing"] = BEARING
    path.write_text(yaml.safe_dump(design), encoding="utf-8")
    with (arm / "forearm" / "subsystem.yaml").open("a", encoding="utf-8") as piece:
        piece.write("\nsurface_friction: 0\n")

    report, _ = run(arm)
    trial = report.requirements[1]
    assert "solver" in trial, trial.get("detail")
    params = trial["solver"]["parameters"]
    assert params["bearing.shoulder.max_runout_mm"] == pytest.approx(0.02)
    assert params["bearing.shoulder.max_tilt_deg"] == pytest.approx(0.190985, abs=1e-6)
    model = _document((arm / "build" / "model.glb").read_bytes())
    joints = {j["id"]: j for j in model["asset"]["extras"]["joints"]}
    assert joints["shoulder"]["bearing"] == BEARING
    assert "bearing" not in joints["elbow"]
    nodes = model["nodes"]
    pieces = {nodes[i]["name"]: nodes[i]["extras"] for i in nodes[0]["children"]}
    assert pieces["forearm"]["surface_friction"] == 0
    assert "surface_friction" not in pieces["upper_arm"]
