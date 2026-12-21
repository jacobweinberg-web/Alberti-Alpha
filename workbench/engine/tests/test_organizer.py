import json
import shutil
from pathlib import Path

import pytest
import yaml

from tcad import objectives
from tcad.cli import selection_context
from tcad.pipeline import run
from tcad.schema import load_design


@pytest.fixture
def holder(tmp_path):
    return shutil.copytree(Path(__file__).parents[2] / "examples/tool_organizer", tmp_path / "holder",
                           ignore=shutil.ignore_patterns("build", ".history", ".tcad", "__pycache__"))


def test_diameter_change_preserves_selected_bore_and_objectives(holder):
    from tcad.inspection_views import _draw, _load

    def faces():
        scene = _load(holder / "build/model.glb", {})
        return tuple(_draw(scene, (0, 0, side)).tobytes() for side in (1, -1))

    first, tree = run(holder)
    top, bottom = faces()
    face = "holder/face:rear_middle"
    assert first.to_json()["verdict"] == "passed"
    assert first.coverage["unmapped"] == []
    assert selection_context(tree, face)["entity"]["diameter_mm"] == 12.6
    src = holder / "holder/model.py"
    src.write_text(src.read_text().replace("(0, 10, 12.6, 18)", "(0, 10, 14.6, 18)"))
    path = holder / "design.yaml"
    spec = yaml.safe_load(path.read_text())
    row = next(r for r in spec["requirements"] if r["id"] == "REQ-REAR-MIDDLE")
    row["bore"]["shank_mm"] = 14
    row["statement"] = row["statement"].replace("12 mm", "14 mm")
    path.write_text(yaml.safe_dump(spec))
    tree = load_design(holder)
    change = objectives.inspect(tree)
    assert change["changes"]
    objectives.accept(tree, change["proposal_sha256"], "Replace rear middle tool")
    after, tree = run(holder)
    assert after.to_json()["verdict"] == "passed"
    assert selection_context(tree, face)["entity"]["diameter_mm"] == 14.6
    new_top, new_bottom = faces()
    assert new_top != top and new_bottom == bottom
    assert not after.ids_removed and not after.ids_added


@pytest.mark.parametrize("replacement,field", [
    ("(-20, -10, 10.6, 18)", "diameter_mm"),
    ("(-19, -10, 8.6, 18)", "x_mm"),
    ("(-20, -10, 8.6, 16)", "depth_mm"),
    ("(-20, -10, 8.6, 21)", None),
])
def test_budget_pass_cannot_mask_wrong_bore(holder, replacement, field):
    src = holder / "holder/model.py"
    src.write_text(src.read_text().replace("(-20, -10, 8.6, 18)", replacement))
    report, _ = run(holder)
    assert all(b["status"] == "pass" for b in report.budgets)
    rows = {r["id"]: r for r in report.requirements}
    assert rows["REQ-FRONT-LEFT"]["status"] == "fail"
    if field:
        assert field in rows["REQ-FRONT-LEFT"]["evidence"]["measured"]
    if field == "x_mm":
        assert rows["REQ-PITCH"]["status"] == "fail"
    assert report.to_json()["verdict"] == "failed"


def test_description_alone_cannot_verify_socket_dimensions(holder):
    path = holder / "design.yaml"
    spec = yaml.safe_load(path.read_text())
    del spec["requirements"]
    path.write_text(yaml.safe_dump(spec))
    report, _ = run(holder)
    assert "8 mm" in report.coverage["unmapped"]
    assert report.to_json()["verdict"] == "incomplete"
    brief = json.loads((holder / "build/brief.json").read_bytes())
    assert any("socket dimensions" in s for s in brief["open"])


def test_slot_and_shaft_fit_can_fail_despite_nominal_dimensions(holder):
    path = holder / "design.yaml"
    spec = yaml.safe_load(path.read_text())
    spec["requirements"][0]["bore"].update(min_wall_mm=2, fit={
        "shaft_tolerance_mm": 0.05, "bore_tolerance_mm": 0.1,
        "min_clearance_mm": 0.45, "max_clearance_mm": 0.75,
    })
    spec["requirements"][1]["bore"]["fit"] = {
        "shaft_tolerance_mm": 0.05, "bore_tolerance_mm": 0.1,
        "shaft_position_mm": 0.1, "bore_position_mm": 0.1,
        "min_clearance_mm": 0.05, "max_clearance_mm": 1.15,
    }
    spec["requirements"].append({
        "id": "REQ-KEY", "statement": "Seat the key", "metric": "slot_error_mm", "max": 0.01,
        "slot": {"piece": "holder", "tag": "key", "center_mm": [0, 0, 21], "axis": "x",
                 "width_mm": 4, "length_mm": 16, "depth_mm": 5, "min_floor_mm": 16},
    })
    spec["purpose"] += " Keep a 2 mm sidewall and a 16 x 4 mm slot, 5 mm deep with a 16 mm floor."
    path.write_text(yaml.safe_dump(spec))
    src = holder / "holder/model.py"
    src.write_text("from build123d import BuildSketch, SlotOverall, Plane, extrude\n" +
                   src.read_text().replace('        model.tag("top"', '''        with BuildSketch(Plane.XY.offset(16)):
            SlotOverall(16, 4)
        extrude(amount=5, mode=Mode.SUBTRACT)
        model.tag("top"'''))
    first, tree = run(holder)
    assert first.to_json()["verdict"] == "passed"
    assert first.coverage["unmapped"] == []
    assert selection_context(tree, "holder/face:key")["entity"]
    src.write_text(src.read_text().replace("SlotOverall(16, 4)", "SlotOverall(16, 3)")
                   .replace("(-20, -10, 8.6,", "(-20, -10, 8.595,")
                   .replace("(0, -10, 8.6,", "(0.005, -10, 8.6,"))
    report, _ = run(holder)
    rows = {r["id"]: r for r in report.requirements}
    assert rows["REQ-KEY"]["status"] == "fail"
    socket = rows["REQ-FRONT-LEFT"]
    assert socket["value"] < socket["max"] and socket["status"] == "fail"
    assert socket["evidence"]["diametral_clearance_mm"]["min"] == pytest.approx(0.445)
    fixed = rows["REQ-FRONT-MIDDLE"]
    assert fixed["value"] < fixed["max"] and fixed["status"] == "fail"
    assert fixed["evidence"]["diametral_clearance_mm"]["min"] == pytest.approx(0.45)
    assert fixed["evidence"]["fixed_axis_radial_gap_mm"]["min"] == pytest.approx(0.02)
    assert report.to_json()["verdict"] == "failed"


def test_strict_export_refuses_weakened_envelope(holder, tmp_path):
    from tcad.cli import main

    path = holder / "design.yaml"
    path.write_text(path.read_text().replace("65 x 45 x 25", "50 x 45 x 25"))
    out = tmp_path / "package"
    assert main(["export", str(holder), "--require-pass", "--out", str(out)]) == 2
    report = json.loads((holder / "build/report.json").read_bytes())
    assert report["verdict"] == "incomplete"
    assert any("envelope_x_mm" in issue and "limit of 50" in issue for issue in report["open"])
    assert not out.exists()


def test_invalid_density_cannot_reuse_prior_pass(holder, tmp_path):
    from tcad.cli import main
    from tcad.schema import SchemaError

    assert run(holder)[0].to_json()["verdict"] == "passed"
    path = holder / "holder/subsystem.yaml"
    path.write_text(path.read_text().replace("density_g_cm3: 1.24", "density_g_cm3: true"))
    with pytest.raises(SchemaError):
        load_design(holder)
    out = tmp_path / "export"
    assert main(["export", str(holder), "--out", str(out), "--require-pass"]) == 2
    assert not out.exists()


def test_estimated_density_leaves_approval_open(holder):
    path = holder / "design.yaml"
    spec = yaml.safe_load(path.read_text())
    key = "parts.holder.material.density_g_cm3"
    spec["physical_sources"] = {key: dict(basis="estimated", value=1.24, reference="trial assumption")}
    path.write_text(yaml.safe_dump(spec))
    report, _ = run(holder)
    assert report.to_json()["verdict"] == "incomplete"
    assert any(key in reason for reason in report.open)
