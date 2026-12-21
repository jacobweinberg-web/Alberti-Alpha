"""Four-node constant-strain tetrahedron, small-strain isotropic elasticity."""
import math
from numbers import Real

import numpy as np


def _array(data: np.ndarray, shape: tuple[int, ...]) -> np.ndarray:
    values = np.asarray(data)
    if values.shape != shape or values.dtype.kind not in "iuf":
        raise ValueError(f"Expected real numbers with shape {shape}")
    values = values.astype(float, copy=False)
    if not np.isfinite(values).all():
        raise ValueError("Expected finite values")
    return values


def element(points_mm: np.ndarray, young_mpa: float, poisson: float) -> tuple[float, np.ndarray, np.ndarray]:
    """Return volume in mm^3, stiffness in N/mm and stress per displacement in MPa/mm.

    Displacements are xyz per node. Stress components are xx, yy, zz, xy, yz, zx.
    """
    points = _array(points_mm, (4, 3))
    for value in (young_mpa, poisson):
        if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
            raise ValueError("Expected finite elastic properties")
    young, nu = float(young_mpa), float(poisson)
    if young <= 0 or not -1 < nu < 0.5:
        raise ValueError("Require positive Young's modulus and -1 < Poisson's ratio < 0.5")

    try:
        with np.errstate(over="raise", invalid="raise", divide="raise"):
            edges = points[1:] - points[0]
            longest = np.linalg.norm(points[:, None] - points[None, :], axis=2).max()
            if not longest or abs(np.linalg.det(edges / longest)) <= 1e-5:
                raise ValueError("Degenerate or sliver tetrahedron")
            volume = abs(np.linalg.det(edges)) / 6
            # N_i(x_j) - N_i(x_0) = gradient(N_i) dot (x_j - x_0).
            gradients = np.linalg.inv(edges).T
            gradients = np.vstack((-gradients.sum(axis=0), gradients))
            strain = np.zeros((6, 12))
            for i in range(3):
                strain[i, i::3] = gradients[:, i]
            for row, (i, j) in enumerate(((0, 1), (1, 2), (2, 0)), 3):
                strain[row, i::3] = gradients[:, j]
                strain[row, j::3] = gradients[:, i]

            shear = young / (2 * (1 + nu))
            elasticity = np.diag([2 * shear] * 3 + [shear] * 3)
            elasticity[:3, :3] += 2 * shear * nu / (1 - 2 * nu)
            stress = elasticity @ strain
            stiffness = volume * (strain.T @ stress)
    except (ArithmeticError, np.linalg.LinAlgError) as exc:
        raise ValueError("Tetrahedron exceeds numerical range") from exc
    if not volume > 0 or not np.isfinite(stiffness).all() or not (stiffness.diagonal() > 0).all():
        raise ValueError("Invalid element scale")
    return float(volume), stiffness, stress


def von_mises(stress: np.ndarray) -> float:
    """Equivalent stress for xx, yy, zz, xy, yz, zx in the input stress units."""
    x, y, z, xy, yz, zx = _array(stress, (6,)).tolist()
    result = math.hypot(
        (x - y) / math.sqrt(2), (y - z) / math.sqrt(2), (z - x) / math.sqrt(2),
        math.sqrt(3) * xy, math.sqrt(3) * yz, math.sqrt(3) * zx,
    )
    if not math.isfinite(result):
        raise ValueError("Equivalent stress exceeds numerical range")
    return result
