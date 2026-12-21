import json
from pathlib import Path

import pytest

from tcad.structural_study import run
from tcad.cli import main

STUDY = Path(__file__).parents[2] / "examples" / "cantilever" / "study.json"


def test_tube_bending_matches_cad_section_and_separate_corner_modulus():
    from build123d import RectangleRounded, extrude
    from tcad.beam_study import tube_bending

    dims = dict(width_mm=80, height_mm=120, wall_mm=6, outer_radius_mm=20.1)
    section = tube_bending(**dims, flat_modulus_mpa=185778, corner_modulus_mpa=185360)
    slice_mm = extrude(RectangleRounded(80, 120, 20.1) - RectangleRounded(68, 108, 14.1), amount=1)
    # Remove the unit extrusion's contribution to the 3D second moment.
    inertia = slice_mm.matrix_of_inertia[0][0] - slice_mm.volume / 12
    assert section["inertia_mm4"] == pytest.approx(inertia)
    assert section["rigidity_n_mm2"] == pytest.approx(696062402056.93)
    with pytest.raises(ValueError, match="wall thickness"):
        tube_bending(**{**dims, "wall_mm": 21}, flat_modulus_mpa=1, corner_modulus_mpa=1)


def test_elastic_mesh_modes_and_plastic_response_stay_distinct(capsys):
    assert main(["structures", str(STUDY)]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["engineering_verification"] is False
    assert result["elastic_crosscheck"]["within_tolerance"]
    mesh = result["elastic_mesh"]
    assert mesh["linear_root_stress_mpa"] == pytest.approx(300)
    assert mesh["elastic_displacements_mm"][8] == pytest.approx(1.25)
    assert mesh["elastic_displacements_mm"][-1] == pytest.approx(4)
    assert result["section_response"]["yielded"]
    assert result["solver_status"] == "passed" and result["screening_verdict"] == "failed"
    assert result["section_response"]["residual_tip_deflection_mm"] > 0
    for hz, beta, mode in zip(mesh["bending_hz"], (1.875104, 4.694091, 7.854757), mesh["unit_tip_modes"], strict=True):
        assert hz == pytest.approx(203.845176 * (beta / 1.875104)**2, rel=5e-5)
        assert (mode[0], mode[-1]) == (0, 1)


def test_step_beam_never_substitutes_a_bounding_box_for_missing_material(tmp_path):
    from build123d import Box, Cylinder, export_step

    step = tmp_path / "part.step"
    part = Box(200, 20, 10)
    export_step(part, step)
    data = json.loads(STUDY.read_text())
    study = tmp_path / "study.json"
    study.write_text(json.dumps({k: v for k, v in data.items() if not k.endswith("_mm")}))
    assert run(study, step)["inputs"]["length_mm"] == pytest.approx(200)
    export_step(Box(200, 20, 11), step)
    with pytest.raises(ValueError, match="height_mm"):
        run(STUDY, step)
    export_step(part - Cylinder(2, 15), step)
    with pytest.raises(ValueError, match="cutouts"):
        run(study, step)
