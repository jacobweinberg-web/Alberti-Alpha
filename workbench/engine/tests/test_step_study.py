import json
from pathlib import Path

import numpy as np
import pytest
from build123d import Box, export_step

from tcad.structural_study import run
from tcad.solid import analyze

EXAMPLE = Path(__file__).parents[2] / "examples/step_solid/study.json"


def test_step_traction_recovers_patch_and_replays_without_meshing(tmp_path):
    step = tmp_path / "block.step"
    export_step(Box(40, 20, 10), step)
    study = json.loads(EXAMPLE.read_text())
    study["supports"] = [{"face": axis + "_min", "axes": axis} for axis in "xyz"]
    path = tmp_path / "axial.json"
    path.write_text(json.dumps(study))
    result = run(path, step)
    assert result["geometry"]["face_areas_mm2"]["x_max"] == pytest.approx(200)
    assert result["elastic_crosscheck"]["within_tolerance"]
    mesh = result["mesh_study"]
    assert analyze(mesh)["displacements_mm"] == result["displacements_mm"]
    np.testing.assert_allclose(result["von_mises_mpa"], 10, rtol=1e-8)
    assert max(d[0] for d in result["displacements_mm"]) == pytest.approx(0.002)
    np.testing.assert_allclose(np.sum(result["support_reactions_n"], axis=0), [-2000, 0, 0], atol=1e-7)


def test_step_study_requires_geometry():
    with pytest.raises(ValueError, match="requires --step"):
        run(EXAMPLE)


def test_traction_sharing_one_edge_with_a_clamp_replays_as_a_group(tmp_path):
    step = tmp_path / "block.step"
    export_step(Box(40, 20, 10), step)
    study = json.loads(EXAMPLE.read_text())
    study["loads"] = [{"face": "z_max", "total_force_n": [0, 0, -10]}]
    path = tmp_path / "top.json"
    path.write_text(json.dumps(study))
    result = run(path, step)
    mesh = result["mesh_study"]
    assert set(mesh["loads"][0]["nodes"]) & set(mesh["supports"][0]["nodes"])
    assert analyze(mesh)["displacements_mm"] == result["displacements_mm"]
    np.testing.assert_allclose(np.sum(result["support_reactions_n"], axis=0), [0, 0, 10], atol=1e-7)


def test_load_on_a_restrained_axis_cannot_hide_behind_a_free_load(tmp_path):
    from tcad.automatic import STRESS, evaluate, simulate
    from tcad.schema import StructuralCase

    data = json.loads(EXAMPLE.read_text())
    data["size_mm"] = 6
    data["supports"] = [{"face": axis + "_min", "axes": axis} for axis in "xyz"]
    # The free face still produces a converged 10 MPa field if the clamp absorbs the other load.
    data["loads"].append({"face": "x_min", "total_force_n": [100000, 0, 0]})
    case = StructuralCase.model_validate({"id": "tension", "piece": "block", "study": data})
    result = evaluate(simulate(case, Box(40, 20, 10), tmp_path), STRESS, 20)
    assert result["status"] == "not_checked"
    assert "x_min acts along restrained x" in result["detail"]
