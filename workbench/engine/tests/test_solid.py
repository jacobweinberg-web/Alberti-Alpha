import hashlib
import json
from pathlib import Path

import numpy as np
import pytest

from tcad.cli import main
from tcad.solid import analyze

STUDY = Path(__file__).parents[2] / "examples/solid_block/study.json"


def test_uniform_tension_recovers_the_full_displacement_field_and_reaction(capsys):
    assert main(["structures", str(STUDY), "--require-pass"]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["solver_status"] == result["screening_verdict"] == "passed"
    assert not result["engineering_verification"]
    assert result["input_sha256"] == hashlib.sha256(STUDY.read_bytes()).hexdigest()
    assert result["volume_mm3"] == pytest.approx(4000)
    assert result["von_mises_mpa"] == pytest.approx([10] * 24)
    assert result["displacement_comparisons"][0]["within_tolerance"]
    points = np.array(json.loads(STUDY.read_text())["nodes_mm"])
    np.testing.assert_allclose(result["displacements_mm"], points * [5e-5, -1.5e-5, -1.5e-5], atol=1e-12)
    np.testing.assert_allclose(np.sum(result["support_reactions_n"], axis=0), [-1000, 0, 0], atol=1e-8)
    deformation = result["elastic_crosscheck"]["deformation"]
    assert deformation["max_abs_principal_strain"] == pytest.approx(5e-5)
    assert deformation["min_volume_ratio"] == pytest.approx((1 + 5e-5) * (1 - 1.5e-5)**2, abs=1e-12)
    assert not deformation["small_strain_validated"]


def test_large_hydrostatic_stretch_cannot_pass_with_zero_von_mises(tmp_path, capsys):
    data = json.loads(STUDY.read_text())
    data.update(nodes_mm=[[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]],
                tetrahedra=[[0, 2, 1, 3]], displacement_references=[],
                supports=[{"nodes": [n for n in range(4) if n != i], "axes": axis}
                          for i, axis in enumerate("xyz", 1)],
                loads=[{"nodes": [i+1], "total_force_n": [1000/6 if i == j else 0 for j in range(3)]}
                       for i in range(3)])
    data["material"].update(young_modulus_mpa=1000, poisson_ratio=0.25, yield_strength_mpa=10)
    path = tmp_path / "stretch.json"
    path.write_text(json.dumps(data))
    assert main(["structures", str(path), "--require-pass"]) == 1
    result = json.loads(capsys.readouterr().out)
    assert result["solver_status"] == "passed" and result["screening_verdict"] == "not_checked"
    assert result["max_von_mises_mpa"] == pytest.approx(0)
    deformation = result["elastic_crosscheck"]["deformation"]
    assert deformation["max_omitted_strain"] == pytest.approx(0.125)
    assert deformation["min_volume_ratio"] == pytest.approx(3.375)


def test_large_skew_gradient_cannot_hide_behind_zero_linear_strain():
    from tcad.solid import _deformation
    points = np.vstack([np.zeros(3), np.eye(3)])
    gradient = np.array([[0., 0.5, 0.], [-0.5, 0., 0.], [0., 0., 0.]])
    result = _deformation(points, np.array([[0, 1, 2, 3]]), points @ gradient)
    assert result["max_abs_principal_strain"] == 0
    assert result["max_omitted_strain"] == pytest.approx(0.125)
    assert not result["within_linearization_limit"]


def test_hydrostatic_compression_cannot_pass_after_collapse_or_inversion():
    data = json.loads(STUDY.read_text())
    data.update(nodes_mm=[[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]],
                tetrahedra=[[0, 2, 1, 3]], displacement_references=[],
                supports=[{"nodes": [n for n in range(4) if n != i], "axes": axis}
                          for i, axis in enumerate("xyz", 1)])
    data["material"].update(young_modulus_mpa=200000, poisson_ratio=0.3)
    for force in (10, 200000 / (6 * (1 - 2 * 0.3)), 100000):
        data["loads"] = [{"nodes": [i+1], "total_force_n": [-force if i == j else 0 for j in range(3)]}
                         for i in range(3)]
        if force == 10:
            result = analyze(data)
            assert result["max_von_mises_mpa"] == pytest.approx(0)
            assert result["elastic_crosscheck"]["deformation"]["min_volume_ratio"] == pytest.approx(0.99988**3)
        else:
            with pytest.raises(ValueError, match="Tetrahedron 0 inverted, collapsed"):
                analyze(data)


def test_cells_winding_around_an_edge_may_touch_but_must_not_overlap():
    data = json.loads(STUDY.read_text())
    data.update(nodes_mm=[[0, 0, 0], [0, 0, 1], [2, 0, 0], [-1, 2, 0], [-1, -2, 0],
                          [0, -1, 0], [1, -1, 0]],
                tetrahedra=[[0, 1, i, i+1] for i in range(2, 6)], displacement_references=[],
                supports=[{"nodes": [0, 1, 2], "axes": "xyz"}],
                loads=[{"nodes": [6], "total_force_n": [0, 0, 1]}])
    assert analyze(data)["elastic_crosscheck"]["within_tolerance"]
    # The last cell lies entirely inside the first. Adjacent face checks still pass.
    data["nodes_mm"][5:] = [[1, 0, 0], [-0.5, 1, 0]]
    with pytest.raises(ValueError, match="Overlapping tetrahedra"):
        analyze(data)


def test_external_reference_disagreement_is_separate_from_equilibrium(tmp_path, capsys):
    data = json.loads(STUDY.read_text())
    data["displacement_references"][0].update(expected_mm=0.003, kind="assumed")
    path = tmp_path / "model.json"
    path.write_text(json.dumps(data))
    assert main(["structures", str(path)]) == 1
    result = json.loads(capsys.readouterr().out)
    assert result["elastic_crosscheck"]["within_tolerance"]
    assert result["displacement_comparisons"][0]["residual_mm"] == pytest.approx(-0.001)
    assert result["solver_status"] == "passed" and result["screening_verdict"] == "failed"
    assert not result["engineering_verification"]


def test_strict_mode_rejects_yield_even_when_solver_and_reference_agree(tmp_path, capsys):
    data = json.loads(STUDY.read_text())
    data["material"]["yield_strength_mpa"] = 1
    path = tmp_path / "yield.json"
    path.write_text(json.dumps(data))
    assert main(["structures", str(path), "--require-pass"]) == 1
    result = json.loads(capsys.readouterr().out)
    assert result["solver_status"] == "passed" and result["screening_verdict"] == "failed"
    assert result["yield_screen"] == "at_or_above_yield"


@pytest.mark.parametrize("axis", ["x", "y", "z"])
def test_a_free_axial_load_cannot_mask_a_restrained_load_group(axis):
    data = json.loads(STUDY.read_text())
    data["loads"].append({"nodes": [0], "total_force_n": [100000 if a == axis else 0 for a in "xyz"]})
    with pytest.raises(ValueError, match=f"All {axis} loads act on restrained {axis}"):
        analyze(data)


@pytest.mark.parametrize("case", ["unrestrained", "duplicate", "overlap", "missing_source", "unused",
                                  "unsupported", "bad_load", "prescribed"])
def test_invalid_model_never_returns_a_result(case):
    data = json.loads(STUDY.read_text())
    if case == "unrestrained":
        data["supports"].pop()
    elif case == "duplicate":
        data["tetrahedra"].append(data["tetrahedra"][0][::-1])
    elif case == "overlap":
        data["nodes_mm"].append([8, 2, 1])
        data["tetrahedra"].append([0, 4, 6, 20])
    elif case == "missing_source":
        data["provenance"]["material"] = " "
    elif case == "unused":
        data["nodes_mm"].append([100, 100, 100])
    elif case == "unsupported":
        data["material"]["poisson_ratio"] = 0.5
    elif case == "bad_load":
        data["loads"][0]["nodes"] = [16, 16]
    else:
        data["displacement_references"][0]["node"] = 0
    with pytest.raises(ValueError):
        analyze(data)
