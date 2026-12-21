import json
import shutil
from pathlib import Path

import pytest

from tcad.cli import main


@pytest.fixture
def design(tmp_path):
    return shutil.copytree(Path(__file__).parents[2] / "examples/auto_shelf", tmp_path / "shelf",
                           ignore=shutil.ignore_patterns("build", ".history", ".tcad", "__pycache__"))


def test_concept_keeps_failed_geometry_visible_without_pinning_or_publishing(design, tmp_path):
    out = tmp_path / "first"
    command = ["concept", str(design), "--out", str(out)]
    original = {p: p.read_bytes() for p in design.rglob("*") if p.is_file()}
    assert main(command) == 1
    first = json.loads((out / "comparison.json").read_bytes())
    assert first["stage"] == "concept" and first["checks"] == "failed"
    assert any("REQ-MASS" in issue for issue in first["issues"])
    assert "silhouette.png" in first["views"] and (out / "silhouette.png").is_file()
    assert (out / "model.glb").is_file() and not (out / "build").exists()
    assert {p: p.read_bytes() for p in design.rglob("*") if p.is_file()} == original
    assert main(command) == 2
    assert main(["concept", str(design), "--out", str(design / "build")]) == 2
    (design / "params.json").write_text('{"width_mm":100}')
    other = tmp_path / "second"
    assert main(["concept", str(design), "--out", str(other)]) == 0
    second = json.loads((other / "comparison.json").read_bytes())
    assert second["checks"] == "passed"
    assert first["source_sha256"] != second["source_sha256"]
    assert first["requirements_sha256"] == second["requirements_sha256"]
    assert not (design / ".tcad").exists() and not (design / ".history").exists()


def test_selects_closest_passing_width_and_exports_that_exact_trial(design, tmp_path):
    out = tmp_path / "results"
    command = ["complete", str(design), "--out", str(out)]
    original = (design / "params.json").read_bytes()
    assert main(command) == 0
    comparison = json.loads((out / "comparison.json").read_bytes())
    assert [t["parameters"]["width_mm"] for t in comparison["attempts"]] == [120, 110, 100]
    assert [t["verdict"] for t in comparison["attempts"]] == ["failed", "failed", "passed"]
    assert comparison["stop"] == "closest_pass"
    for trial in comparison["attempts"]:
        data = json.loads((out / trial["folder"] / "build/report.json").read_bytes())
        assert all(data[key] == value for key, value in comparison["reference"].items())
        assert trial["mass_g"] == data["mass_g"]
    selected = out / comparison["selected"]
    assert json.loads((selected / "build/report.json").read_bytes()) == json.loads((out / "package/report.json").read_bytes())
    assert (out / "package/assembly.step").stat().st_size > 0
    assert (design / "params.json").read_bytes() == original
    assert not (design / "build").exists() and not (design / ".tcad").exists()
    assert main(command) == 2


@pytest.mark.parametrize("budget,stop", [(1, "budget"), (2, "exhausted")])
def test_no_export_for_unmet_targets(design, tmp_path, budget, stop):
    out = tmp_path / "results"
    plan = {"parameters": {"width_mm": [120, 90]}, "max_builds": budget}
    (design / "search.json").write_text(json.dumps(plan))
    assert main(["complete", str(design), "--out", str(out)]) == 1
    result = json.loads((out / "comparison.json").read_bytes())
    assert result["selected"] is None and result["stop"] == stop
    assert not (out / "package").exists()
    assert len(result["attempts"]) == budget


def test_incomplete_is_never_exported_even_if_geometry_passes(design, tmp_path):
    path = design / "design.yaml"
    path.write_text(path.read_text().replace("max: 25", "max: 35") + "\nbudgets: {cost_usd: 12}\n")
    (design / "search.json").write_text('{"parameters":{"width_mm":[100,120]},"max_builds":1}')
    out = tmp_path / "results"
    assert main(["complete", str(design), "--out", str(out)]) == 1
    comparison = json.loads((out / "comparison.json").read_bytes())
    assert comparison["attempts"][0]["verdict"] == "incomplete"
    assert not (out / "package").exists()


def test_pending_objective_and_bad_search_are_refused_before_build(design, tmp_path):
    from tcad import objectives
    from tcad.schema import load_design

    command = ["complete", str(design), "--out", str(tmp_path / "results")]
    path = design / "design.yaml"
    original = path.read_text()
    tree = load_design(design)
    objectives.baseline(tree, {}, objectives.inspect(tree)["current"]["criteria"], False)
    path.write_text(original.replace("max: 25", "max: 35"))
    assert main(command) == 2
    path.write_text(original)
    (design / "search.json").write_text('{"parameters":{"unknown":[1,2]},"max_builds":2}')
    assert main(command) == 2
    assert not (tmp_path / "results").exists()
