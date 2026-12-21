"""A clear slide stroke alone cannot establish dispenser function."""

import shutil
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from build123d import Box, Cylinder, Pos

from tcad.coverage import coverage
from tcad.gate import check_gate
from tcad.pipeline import Built, Joint, Report, criteria, run
from tcad.schema import SchemaError, load_design


@pytest.fixture
def folder(tmp_path):
    return shutil.copytree(Path(__file__).parents[2] / "examples/sliding_gate", tmp_path / "gate",
                           ignore=shutil.ignore_patterns("build", ".history", ".tcad", "__pycache__"))


def test_gate_and_operating_limit_are_independent(folder):
    report, _ = run(folder)
    assert report.to_json()["verdict"] == "passed"
    rows = {row["id"]: row for row in report.requirements}
    assert rows["REQ-gate"]["value"] == 0
    assert rows["REQ-x"]["value"] == pytest.approx(84)
    previous = criteria(load_design(folder))
    path = folder / "design.yaml"
    spec = yaml.safe_load(path.read_text())
    spec["connections"][0]["slide"]["range_mm"] = [0, 30]
    path.write_text(yaml.safe_dump(spec))
    assert previous != criteria(load_design(folder))
    report, _ = run(folder)
    rows = {row["id"]: row for row in report.requirements}
    assert rows["REQ-gate"]["status"] == "pass"
    assert rows["REQ-x"]["value"] == pytest.approx(94)
    assert rows["REQ-x"]["status"] == "fail"
    assert report.to_json()["verdict"] == "failed"


def test_gate_checks_both_solids_margin_and_obstructions(folder):
    tree = load_design(folder)
    req = next(r for r in tree.spec.requirements if r.gate)
    joint = Joint("travel", "slide", "gate", ["gate"], (0, 0, 0), (1, 0, 0), 0, 20, 0, None, None, None, [])
    base = Pos(0, 0, 2) * Box(64, 38, 4)
    hole = Cylinder(8, 10)
    plate = Box(64, 31.6, 3) - Pos(-20, 0, 0) * hole
    parts = {k: Built(SimpleNamespace(spec=SimpleNamespace(id=k)), part=s)
             for k, s in {"base": base - hole, "gate": plate}.items()}

    def check(x=0):
        parts["gate"].world = Pos(x, 0, 5.5)
        return check_gate(req, tree, parts, [joint])

    assert check()["status"] == "pass"
    offset = check(-2.20784854)
    assert offset["status"] == "fail"
    assert offset["evidence"]["gauge_overlap_mm3"]["gate"] == pytest.approx(68.4662, abs=0.001)
    assert check(0.1)["status"] == "fail"  # smaller gauge still fits
    for edge in (6, 9):
        parts["gate"].part = plate - Pos(edge + 20, 0, 0) * Box(40, 40, 6)
        result = check()
        assert result["status"] == "fail"
        assert result["evidence"]["missing_cover_mm3"] > 0
    parts["gate"].part = plate
    parts["base"].part = base - Pos(0, 0, 6) * hole
    assert check()["status"] == "fail"  # blind floor
    parts["base"].part = base - hole
    parts["cap"] = Built(SimpleNamespace(spec=SimpleNamespace(id="cap")), part=Pos(0, 0, 12) * Box(1, 1, 1))
    assert check()["evidence"]["gauge_overlap_mm3"]["cap"] == pytest.approx(1)
    assert check()["status"] == "fail"


def test_gate_needs_declared_reachable_positions(folder):
    path = folder / "design.yaml"
    data = yaml.safe_load(path.read_text())
    req = data["requirements"].pop()
    path.write_text(yaml.safe_dump(data))
    assert any("gate_error_mm3" in line for line in coverage(load_design(folder), Report("gate"))["unresolved_limits"])
    data["requirements"].append(req)
    req["gate"]["open_mm"] = 21
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(SchemaError, match="inside its range"):
        load_design(folder)
