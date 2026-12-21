import hashlib
import math

from build123d import Box, Cylinder, Pos, export_step
import numpy as np
import pytest

from tcad.step_mesh import mesh


def test_step_converts_units_and_indexes_all_nodes(tmp_path):
    path = tmp_path / "metres.step"
    export_step(Box(0.04, 0.01, 0.01), path)
    # Declare coordinates in metres without rescaling the Cartesian points.
    path.write_bytes(path.read_bytes().replace(b"SI_UNIT(.MILLI.,.METRE.)", b"SI_UNIT($,.METRE.)"))
    result = mesh(path, 5)
    assert result["step_sha256"] == hashlib.sha256(path.read_bytes()).hexdigest()
    assert result["volume_mm3"] == pytest.approx(4000)
    assert result["mesh_volume_mm3"] == pytest.approx(4000)
    assert np.ptp(result["nodes_mm"], axis=0) == pytest.approx([40, 10, 10])
    assert {i for cell in result["tetrahedra"] for i in cell} == set(range(len(result["nodes_mm"])))


def test_step_through_hole_survives_volume_meshing(tmp_path):
    path = tmp_path / "bore.step"
    export_step(Box(40, 20, 10) - Cylinder(3, 20), path)
    result = mesh(path, 5)
    expected = 8000 - 90 * math.pi
    assert result["volume_mm3"] == pytest.approx(expected)
    assert result["mesh_volume_mm3"] == pytest.approx(expected, rel=0.01)
    cells = np.array(result["nodes_mm"])[result["tetrahedra"]]
    centroid_radii = np.linalg.norm(cells.mean(axis=1)[:, :2], axis=1)
    assert centroid_radii.min() > 2.8


def test_rejects_assemblies_and_excessive_refinement(tmp_path):
    path = tmp_path / "two.step"
    export_step(Box(10, 10, 10) + Pos(20, 0, 0) * Box(10, 10, 10), path)
    with pytest.raises(ValueError, match="single solid"):
        mesh(path, 4)
    export_step(Box(10, 10, 10), path)
    with pytest.raises(ValueError, match="too dense"):
        mesh(path, 0.001)
