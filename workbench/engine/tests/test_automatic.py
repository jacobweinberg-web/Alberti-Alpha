import json
import math
import shutil
from pathlib import Path

import pytest
import yaml

from tcad.automatic import DISPLACEMENT, STRESS, evaluate
from tcad.design_tools import inspect_design
from tcad.pipeline import run
from tcad.schema import SchemaError, load_design

EXAMPLE = Path(__file__).parents[2] / "examples" / "automatic_plate"


@pytest.fixture
def plate(tmp_path):
    return shutil.copytree(EXAMPLE, tmp_path / "plate", ignore=shutil.ignore_patterns("build", ".history", "__pycache__"))


def test_actual_build_runs_one_mesh_pair_and_never_reuses_stale_results(plate, monkeypatch):
    # Fully constrained transverse symmetry planes give an exact uniaxial solution.
    (plate / "plate/model.py").write_text(
        "from build123d import Box\nfrom tcad import Model\ndef build():\n"
        "    m = Model()\n    m.part = Box(40, 20, 10)\n    return m\n")
    path = plate / "design.yaml"
    data = yaml.safe_load(path.read_text())
    study = data["structural_cases"][0]["study"]
    study["supports"] = [{"face": axis + "_min", "axes": axis} for axis in "xyz"]
    study["size_mm"] = 6
    path.write_text(yaml.safe_dump(data))
    report, _ = run(plate)
    case = report.structural_cases["tension"]
    assert report.to_json()["verdict"] == "passed", report.to_json()
    assert len(case["trials"]) == 2
    assert report.requirements[0]["evidence"] == {
        "method": "mesh_refinement", "within_tolerance": True, "physically_validated": False,
    }
    assert report.requirements[0]["value"] == pytest.approx(10)
    assert report.requirements[1]["value"] == pytest.approx(math.hypot(0.002, 0.0003, 0.00015))
    assert (plate / "build" / case["stress_view"]).is_file()
    assert report.physics_manifest["tetra.py"] != "unavailable"
    assert inspect_design(plate)["last_build"]["requirements"][0]["status"] == "pass"

    data["structural_cases"][0]["uncertainty"] = {
        "load_fraction": 0.2, "young_modulus_fraction": 0.8,
        "yield_strength_fraction": 0.1, "reference": "Analytic test bounds",
    }
    path.write_text(yaml.safe_dump(data))
    bounded, _ = run(plate)
    assert bounded.requirements_sha256 != report.requirements_sha256
    stress, displacement = bounded.requirements
    assert stress["input_bounds"]["upper"] == pytest.approx(12)
    assert stress["status"] == "pass"
    assert displacement["status"] == "not_checked"
    assert displacement["input_bounds"]["upper"] == pytest.approx(displacement["value"] * 6)
    assert bounded.to_json()["verdict"] == "incomplete"
    brief = json.loads((plate / "build/brief.json").read_bytes())
    assert brief["input_bounds"][displacement["id"]] == displacement["input_bounds"]
    assert inspect_design(plate)["last_build"]["requirements"][1]["input_bounds"] == displacement["input_bounds"]
    del data["structural_cases"][0]["uncertainty"]
    study["loads"][0]["total_force_n"][0] *= 2
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(SchemaError, match="requirements changed"):
        run(plate, expect_requirements=report.requirements_sha256)

    def missing(*args, **kwargs):
        raise ValueError("Missing mesher")

    monkeypatch.setattr("tcad.automatic.solve", missing)
    incomplete, _ = run(plate)
    assert incomplete.to_json()["verdict"] == "incomplete"
    assert all(r["status"] == "not_checked" and r["value"] is None for r in incomplete.requirements)
    saved = json.loads((plate / "build/report.json").read_text())
    assert "stress_view" not in saved["structural_cases"]["tension"]
    assert "Missing mesher" in saved["requirements"][0]["detail"]


def _trial(stress, displacement=0, omitted=1e-8):
    return {STRESS: stress, DISPLACEMENT: displacement,
            "equilibrium": {"deformation": {"max_abs_principal_strain": 0.001, "max_omitted_strain": omitted}}}


def test_both_meshes_and_declared_bounds_must_stay_in_linear_range():
    evidence = {"study": {"material": {"yield_strength_mpa": 250}},
                "trials": [_trial(10), _trial(10, omitted=1.1e-5)], "relative_change": {STRESS: 0}}
    assert evaluate(evidence, STRESS, 20)["status"] == "not_checked"
    evidence["trials"][1] = _trial(10, omitted=9e-6)
    assert evaluate(evidence, STRESS, 20)["status"] == "pass"
    evidence["uncertainty"] = {"load_fraction": 0, "young_modulus_fraction": 0.2,
                               "yield_strength_fraction": 0, "reference": "fixture"}
    assert evaluate(evidence, STRESS, 20)["status"] == "not_checked"


@pytest.mark.parametrize("a,b,limit,status", [(10, 10, 11, "pass"), (10, 10.2, 10.1, "not_checked"),
                                              (10, 12, 20, "not_checked"), (11, 15, 10, "fail")])
def test_limit_and_mesh_uncertainty_are_independent(a, b, limit, status):
    evidence = {"study": {"material": {"yield_strength_mpa": 250}}, "trials": [_trial(a), _trial(b)],
                "relative_change": {STRESS: abs(a-b)/max(a,b)}}
    assert evaluate(evidence, STRESS, limit)["status"] == status


def test_hypothetical_load_is_advisory_and_cannot_change_the_target(plate, monkeypatch):
    def near_limit(case, part, out):
        return {"study": case.study.model_dump(), "piece": case.piece,
                "trials": [_trial(95, 0.0001)] * 2,
                "relative_change": {STRESS: 0, DISPLACEMENT: 0}}

    monkeypatch.setattr("tcad.automatic.simulate", near_limit)
    report, _ = run(plate)
    row = report.requirements[0]
    assert row["status"] == "pass" and row["value"] == 95
    probe, = row["input_sensitivity"]
    assert probe["status"] == "fail" and probe["value"] == pytest.approx(104.5)
    assert probe["advisory_only"] and probe["basis"] == "hypothetical"
    assert report.to_json()["verdict"] == "passed"
    assert not report.open
    assert any("applied_force" in reason for reason in report.not_checked)
    inspection = inspect_design(plate)
    assert inspection["last_build"]["requirements"][0]["input_sensitivity"] == [probe]
    assert inspection["calibration"]["records"][0]["domain"] == "structure"


def test_yield_uncertainty_blocks_elastic_claims_and_preserves_nominal_failures():
    evidence = {"study": {"material": {"yield_strength_mpa": 250}}, "trials": [_trial(200, 1)]*2,
                "relative_change": {STRESS: 0, DISPLACEMENT: 0},
                "uncertainty": {"load_fraction": 0, "young_modulus_fraction": 0,
                                "yield_strength_fraction": 0.2, "reference": "fixture"}}
    assert evaluate(evidence, STRESS, 250, yield_limit=True)["status"] == "not_checked"
    assert evaluate(evidence, DISPLACEMENT, 2)["status"] == "not_checked"
    assert evaluate(evidence, STRESS, 190)["status"] == "fail"


def test_yield_blocks_even_a_repeatable_displacement_pass():
    evidence = {"study": {"material": {"yield_strength_mpa": 250}}, "trials": [_trial(250, 1)]*2,
                "relative_change": {STRESS: 0, DISPLACEMENT: 0}}
    assert evaluate(evidence, STRESS, 250, yield_limit=True)["status"] == "fail"
    assert evaluate(evidence, DISPLACEMENT, 2)["status"] == "not_checked"


@pytest.mark.parametrize("field", ["structural_case", "piece", "study"])
def test_invalid_cases_are_rejected_before_execution(plate, field):
    path = plate / "design.yaml"
    data = yaml.safe_load(path.read_text())
    if field == "structural_case":
        data["requirements"][0][field] = "missing"
    elif field == "piece":
        data["structural_cases"][0][field] = "missing"
    else:
        data["structural_cases"][0]["study"]["loads"] = []
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(SchemaError):
        load_design(plate)
