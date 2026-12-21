import math

import numpy as np
import pytest

from tcad.tetra import element, von_mises

POINTS = np.array([[1, 2, 3], [4, 2, 3], [2, 4, 3], [0, 1, 4]], dtype=float)


def test_constant_stress_patch_and_energy_under_reversed_winding():
    # Uniaxial 80 MPa tension plus three shears. G = 32000 MPa.
    strain = np.array([[1, .1, .2], [.1, -.25, -.3], [.2, -.3, -.25]]) / 1000
    expected = [80, 0, 0, 6.4, -19.2, 12.8]
    for points in (POINTS, POINTS[[3, 1, 2, 0]]):
        volume, stiffness, stress = element(points, 80000, .25)
        motion = (points @ strain).ravel()
        assert volume == pytest.approx(1)
        np.testing.assert_allclose(stress @ motion, expected, atol=1e-10)
        np.testing.assert_allclose(stiffness, stiffness.T, atol=1e-10)
        assert motion @ stiffness @ motion == pytest.approx(.08 + 2 * (.64 + 5.76 + 2.56) / 1000)


def test_all_six_rigid_modes_are_free():
    _, stiffness, stress = element(POINTS, 210000, .3)
    assert np.linalg.matrix_rank(stiffness) == 6
    for axis in np.eye(3):
        for motion in (np.tile(axis, 4), np.cross(axis, POINTS).ravel()):
            np.testing.assert_allclose(stiffness @ motion, 0, atol=1e-8)
            np.testing.assert_allclose(stress @ motion, 0, atol=1e-8)


def test_shape_threshold_is_invariant_under_uniform_scaling():
    for scale in (1e-4, 1, 1e4):
        volume, _, _ = element(POINTS * scale, 1000, 0)
        assert volume == pytest.approx(scale**3, rel=1e-10, abs=0)
        with pytest.raises(ValueError, match="sliver"):
            element(POINTS * [1, 1, 1e-8] * scale, 1000, 0)
        with pytest.raises(ValueError):
            element(POINTS[[0, 1, 2, 2]] * scale, 1000, 0)


@pytest.mark.parametrize("young, nu", [(0, .3), (1000, -1), (1, .5), (np.inf, .2), (1, np.nan)])
def test_invalid_material(young, nu):
    with pytest.raises(ValueError):
        element(POINTS, young, nu)


def test_von_mises_removes_hydrostatic_pressure_and_includes_shear():
    assert von_mises(np.array([100, 100, 100, 0, 0, 0])) == 0
    assert von_mises(np.array([0, -30, 0, 0, 0, 0])) == pytest.approx(30)
    assert von_mises(np.array([8, 8, 8, 3, 4, 0])) == pytest.approx(5 * math.sqrt(3))
    with pytest.raises(ValueError):
        von_mises(np.full(6, np.nan))
