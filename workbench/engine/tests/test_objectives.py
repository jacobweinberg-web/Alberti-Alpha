import json
import shutil
from pathlib import Path

import pytest

from tcad import objectives
from tcad.cli import main
from tcad.design_tools import inspect_design
from tcad.history import design_files
from tcad.pipeline import criteria, run, stale
from tcad.schema import SchemaError, load_design


@pytest.fixture
def folder(tmp_path):
    return shutil.copytree(Path(__file__).parents[2] / "examples/hinged_box", tmp_path / "part",
                           ignore=shutil.ignore_patterns(".tcad", ".history", "__pycache__", "build"))


def test_strict_export_blocks_a_width_omitted_from_the_structured_height_check(folder, tmp_path):
    path = folder / "design.yaml"
    path.write_text(path.read_text(encoding="utf8").replace(
        "Keeps small things:", "Must be less than 50 mm wide. Keeps small things:"), encoding="utf8")
    kit = tmp_path / "out"
    assert main(["export", str(folder), "--out", str(kit), "--require-pass"]) != 0
    report = json.loads((folder / "build/report.json").read_bytes())
    assert report["verdict"] == "incomplete"
    assert any("envelope_x_mm" in gap for gap in report["coverage"]["unresolved_limits"])
    assert not kit.exists()


def test_objectives_survive_clean_rebuild_and_reject_stale_acceptance(folder, capsys):
    path = folder / "design.yaml"
    original = path.read_text(encoding="utf8")
    report, tree = run(folder)
    assert ".tcad/objectives.json" not in design_files(tree)
    assert report.to_json()["verdict"] == "passed", (report.open, report.checks)
    model = folder / "build/model.glb"
    original_model = model.read_bytes()
    assert not stale(tree, report.to_json())
    assert stale(tree, {**report.to_json(), "design": "another_case"})
    model.write_bytes(original_model + b"swapped")
    assert stale(tree, report.to_json())
    model.write_bytes(original_model)
    assert not stale(tree, report.to_json())
    shutil.rmtree(folder / "build")
    path.write_text(original.replace("Keeps small things", "Carries a light").replace("max: 50", "max: 90"))
    proposed = inspect_design(folder)["objectives"]
    assert proposed["changes"]["requirement REQ-SIZE"]["saved"]["max"] == 50
    assert proposed["changes"]["requirement REQ-SIZE"]["proposed"]["max"] == 90
    assert "purpose" in proposed["changes"]
    changed, tree = run(folder)
    assert changed.to_json()["verdict"] == "incomplete"
    assert any("purpose changed" in line for line in changed.open)
    assert any("Requirements changed" in line for line in changed.open)
    path.write_text(original.replace("max: 50", "max: 80"))
    args = ["objectives", str(folder), "--accept", proposed["proposal_sha256"], "--reason", "Changed envelope"]
    assert main(args) == 2
    assert "proposal changed" in capsys.readouterr().err
    args[3] = objectives.inspect(load_design(folder))["proposal_sha256"]
    assert main(args) == 0
    memory = json.loads(capsys.readouterr().out)
    assert not memory["changes"]
    assert memory["record"]["original"]["criteria"]["requirement REQ-SIZE"]["max"] == 50
    assert memory["record"]["active"]["criteria"]["requirement REQ-SIZE"]["max"] == 80
    assert memory["record"]["reason"] == "Changed envelope"
    path.write_text(original)
    assert stale(load_design(folder), report.to_json())
    restored, _ = run(folder)
    assert restored.to_json()["verdict"] == "incomplete"


def test_first_assist_clamp_and_moved_payload_need_objective_review(folder):
    from tcad.schema import Load, SimulationForce

    tree = load_design(folder)
    lid = tree.spec.connections[0]
    lid.hinge.load = Load(mass_g=500, at_mm=(0, -20, 0))
    original = criteria(tree)
    objectives.baseline(tree, {}, original, False)
    lid.hinge.load = Load(mass_g=500, at_mm=(0, 20, 0))
    tree.spec.mounted = "bench clamp"
    tree.spec.simulation_forces = [SimulationForce(piece="lid", force_n=(0, 0, 0.03), duration_s=1)]
    record, changes = objectives.baseline(tree, {}, criteria(tree), False)
    assert record.active.criteria == original
    assert changes == ["attached payloads changed", "base support changed", "simulation inputs changed"]


def test_payload_contact_and_starting_pose_require_objective_review(tmp_path):
    root = shutil.copytree(Path(__file__).parents[2] / "examples/robot_arm", tmp_path / "arm",
                           ignore=shutil.ignore_patterns(".tcad", ".history", "__pycache__", "build"))
    tree = load_design(root)
    cup = next(c for c in tree.spec.connections if c.id == "cup_on_forearm")
    original = criteria(tree)
    objectives.baseline(tree, {}, original, False)
    cup.contact = True
    loose = criteria(tree)
    assert objectives.baseline(tree, {}, loose, False)[1] == ["payload placements changed"]
    cup.offset_mm = (20, 0, 0)
    assert criteria(tree)["payload placements"] != loose["payload placements"]
    cup.contact = False
    assert objectives.baseline(tree, {}, criteria(tree), False)[1] == ["payload placements changed"]


def test_legacy_baseline_and_corrupt_record(folder):
    tree = load_design(folder)
    judged = criteria(tree)
    previous = {**judged, "mass_g budget of the design": 50}
    record, changes = objectives.baseline(tree, {"criteria": previous}, judged, False)
    assert record.original.criteria == previous and changes
    saved = folder / ".tcad/objectives.json"
    data = json.loads(saved.read_text())
    data["active"]["criteria"] = judged
    saved.write_text(json.dumps(data))
    with pytest.raises(SchemaError, match="Cannot trust"):
        objectives.baseline(tree, {}, judged, False)
    saved.unlink()
    with pytest.raises(SchemaError, match="Missing"):
        objectives.baseline(tree, {"objective_revision": 1}, judged, False)

def test_plan_establishes_objectives_before_first_model_build(folder, capsys):
    assert main(["plan", str(folder)]) == 0
    capsys.readouterr()
    path = folder / "design.yaml"
    path.write_text(path.read_text().replace("max: 50", "max: 100"))
    assert main(["plan", str(folder)]) == 0
    assert "Pending objective differences: requirement REQ-SIZE" in capsys.readouterr().out
    saved = inspect_design(folder)["objectives"]["record"]
    assert saved["active"]["criteria"]["requirement REQ-SIZE"]["max"] == 50


def test_connector_move_locks_the_module_and_unrelated_geometry(tmp_path, capsys):
    case = shutil.copytree(Path(__file__).parents[2] / "examples/sliding_case", tmp_path / "case",
                           ignore=shutil.ignore_patterns(".tcad", ".history", "__pycache__", "build"))
    manifest = case / "design.yaml"
    base = case / "base/model.py"
    lid = case / "lid/model.py"
    good, tree = run(case)
    assert good.to_json()["verdict"] == "passed"
    assert any(c.kind == "slide_retention" and c.status == "pass" for c in good.checks)
    args = ["objectives", str(case), "--move-connector", "REQ-PORT", "--to-mm"]
    assert main([*args, "-27", "6", "8"]) == 2
    assert main([*args, "-28", "6", "8"]) == 0
    assert stale(tree, good.to_json())
    memory = json.loads(capsys.readouterr().out)
    assert list(memory["changes"]) == ["requirement REQ-PORT"]
    spec = manifest.read_text()
    manifest.write_text(spec.replace("[-28, 0, 8]", "[-28, 6, 8]"))
    wrong, _ = run(case)
    port = next(row for row in wrong.requirements if row["id"] == "REQ-PORT")
    assert port["status"] == "fail" and port["value"] == pytest.approx(84)
    base.write_text(base.read_text().replace("Pos(-27, 0,", "Pos(-27, 6,"))
    shifted, tree = run(case)
    assert shifted.to_json()["verdict"] == "passed"
    assert any(c.kind == "revision" and c.status == "pass" for c in shifted.checks)
    record = objectives.read(tree)
    tree.spec.requirements[-2].insertion.center_mm = (0, 6, 8)
    assert objectives.check_move(record, tree, shifted.requirements)[0] == "fail"
    lid.write_text(lid.read_text().replace("33.4", "33.2"))
    edited, _ = run(case, expect_requirements=shifted.requirements_sha256)
    assert edited.to_json()["verdict"] == "failed"
    assert any(c.kind == "revision" and c.status == "fail" for c in edited.checks)
