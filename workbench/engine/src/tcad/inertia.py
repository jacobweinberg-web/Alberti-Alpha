"""Rigid-body mass properties of uniform-density CAD solids in a shared local frame."""

import math
from collections.abc import Iterable

from build123d import Part
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Pnt


def inertia_g_mm2(centre: tuple[float, float, float], components: Iterable[tuple[Part, float]],
                  points: Iterable[tuple[float, tuple[float, float, float]]] = ()) -> list[list[float]] | None:
    """Combine the centroidal tensors and parallel-axis shifts about the assembly's centre."""
    result = [[0.0] * 3 for _ in range(3)]
    def shift_mass(grams, position, tensor=None, volume=1.0):
        offset = [a - b for a, b in zip(position, centre)]
        for i in range(3):
            for j in range(i, 3):
                shift = sum(d * d for k, d in enumerate(offset) if k != i) if i == j else -offset[i] * offset[j]
                intrinsic = tensor.Value(i + 1, j + 1) / volume if tensor is not None else 0.0
                result[i][j] += grams * (intrinsic + shift)
                result[j][i] = result[i][j]

    for shape, grams in components:
        props = GProp_GProps(gp_Pnt(*centre))
        BRepGProp.VolumeProperties_s(shape.wrapped, props)
        volume = props.Mass()
        if not (volume > 0 and grams > 0 and math.isfinite(volume) and math.isfinite(grams)):
            return None
        shift_mass(grams, props.CentreOfMass().Coord(), props.MatrixOfInertia(), volume)
    for grams, position in points:
        shift_mass(grams, position)
    if any(result[i][i] <= 0 for i in range(3)) or not all(math.isfinite(x) for row in result for x in row):
        return None
    return result
