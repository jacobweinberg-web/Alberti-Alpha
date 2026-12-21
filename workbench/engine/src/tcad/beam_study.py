"""Planar beam elements for an independent elastic check of the cantilever study."""
import hashlib
import math
from pathlib import Path

import numpy as np
import scipy
from scipy.linalg import eigh, solve

from tcad.structures import Cantilever, analyze


def tube_bending(*, width_mm: float, height_mm: float, wall_mm: float, outer_radius_mm: float,
                 flat_modulus_mpa: float, corner_modulus_mpa: float) -> dict:
    """Elastic rigidity about the centroidal width axis of a uniform-wall rounded tube."""
    b, h, t, r = width_mm, height_mm, wall_mm, outer_radius_mm
    for value in (b, h, t, r, flat_modulus_mpa, corner_modulus_mpa):
        if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
            raise ValueError("Expected finite positive tube dimensions and moduli")
    if not t <= r <= min(b, h) / 2 or 2*t >= min(b, h):
        raise ValueError("Invalid wall thickness or corner radius")
    d = h / 2 - r
    inner = r - t
    # Two flanges and two webs, plus four quarter-annuli about offset centres.
    flat = ((b - 2*r) * (h**3 - (h - 2*t)**3) + 2*t * (2*d)**3) / 12
    corner = math.pi * (d*d * (r*r - inner**2) + (r**4 - inner**4) / 4)
    corner += 8*d * (r**3 - inner**3) / 3
    rigidity = flat * flat_modulus_mpa + corner * corner_modulus_mpa
    return {"inertia_mm4": flat + corner, "rigidity_n_mm2": rigidity,
            "effective_modulus_mpa": rigidity / (flat + corner)}


def elastic_mesh(beam: Cantilever, elements: int) -> dict:
    """Cubic Hermite interpolation. Each node stores displacement and slope times element length."""
    if type(elements) is not int or not 2 <= elements <= 64:
        raise ValueError("Expected 2 to 64 beam elements")
    dx = beam.length_mm / (1000 * elements)
    height = beam.height_mm / 1000
    area = height * beam.width_mm / 1000
    inertia = area * height**2 / 12
    rigidity = beam.young_modulus_mpa * 1e6 * inertia
    element_k = rigidity / dx**3 * np.array([
        [12, 6, -12, 6], [6, 4, -6, 2], [-12, -6, 12, -6], [6, 2, -6, 4],
    ])
    element_m = beam.density_kg_m3 * area * dx / 420 * np.array([
        [156, 22, 54, -13], [22, 4, 13, -3], [54, 13, 156, -22], [-13, -3, -22, 4],
    ])
    size = 2 * (elements + 1)
    stiffness = np.zeros((size, size))
    mass = np.zeros_like(stiffness)
    for start in range(0, size - 2, 2):
        block = slice(start, start + 4)
        stiffness[block, block] += element_k
        mass[block, block] += element_m
    # Eliminate the clamped node before solving both problems.
    k = stiffness[2:, 2:]
    force = np.zeros(size - 2)
    force[-2] = beam.tip_force_n
    displacements = solve(k, force, assume_a="pos")
    root_moment = abs(stiffness[1, 2:] @ displacements) * dx
    # Largest eigenvalues of M v = lambda K v give the lowest bending frequencies.
    inverse, modes = eigh(mass[2:, 2:], k, subset_by_index=[size - 5, size - 3])
    if np.any(inverse <= 0):
        raise ValueError("Nonpositive modal eigenvalue")
    return {
        "elements": elements,
        "linear_tip_deflection_mm": float(displacements[-2] * 1000),
        "linear_root_stress_mpa": float(root_moment * height / (2 * inertia * 1e6)),
        "first_bending_hz": 1 / (2 * math.pi * math.sqrt(inverse[-1])),
        "bending_hz": (1 / (2 * math.pi * np.sqrt(inverse[::-1]))).tolist(),
        "node_positions_mm": np.linspace(0, beam.length_mm, elements + 1).tolist(),
        "elastic_displacements_mm": [0.0, *(1000 * displacements[::2]).tolist()],
        "unit_tip_modes": [[0.0, *(v[::2] / v[-2]).tolist()] for v in modes.T[::-1]],
    }


def _step_dimensions(path: Path) -> dict:
    from build123d import GeomType, import_step

    try:
        shape = import_step(str(path))
        solids = shape.solids()
        if len(solids) != 1 or not shape.is_valid:
            raise ValueError("Expected exactly one valid solid")
        solid = solids[0]
        faces = solid.faces()
        x, y, z = solid.bounding_box().size
        if (len(faces) != 6 or any(f.geom_type != GeomType.PLANE for f in faces)
                or not math.isclose(solid.volume, x * y * z, rel_tol=1e-8)):
            raise ValueError("Expected a solid axis-aligned rectangular beam without cutouts")
        return dict(length_mm=x, width_mm=y, height_mm=z)
    except (RuntimeError, TypeError, IndexError) as error:
        raise ValueError("Cannot read STEP beam geometry") from error


def analyze_beam(data: dict, step: Path | None = None) -> dict:
    geometry = {"source": "declared"}
    if step is not None:
        digest = hashlib.sha256(step.read_bytes()).hexdigest()
        dimensions = _step_dimensions(step)
        if digest != hashlib.sha256(step.read_bytes()).hexdigest():
            raise ValueError("STEP geometry changed during import")
        for key, value in dimensions.items():
            data.setdefault(key, value)
        geometry = {"source": "STEP", "sha256": digest, "measured_mm": dimensions}
    beam = Cantilever.model_validate(data)
    if step is not None:
        for key, value in dimensions.items():
            if not math.isclose(getattr(beam, key), value, abs_tol=1e-6):
                raise ValueError(f"STEP dimension mismatch for {key}")
    result = analyze(data)
    with np.errstate(over="raise", invalid="raise", divide="raise"):
        coarse, fine = (elastic_mesh(beam, n) for n in (8, 16))
    keys = ("linear_tip_deflection_mm", "linear_root_stress_mpa", "first_bending_hz")
    errors = {key: abs(fine[key] - result[key]) / max(abs(result[key]), 1e-15) for key in keys}
    mesh_change = [abs(a / b - 1) for a, b in zip(coarse["bending_hz"], fine["bending_hz"], strict=True)]
    return {
        "schema": "tcad.beam-study/1", "engineering_verification": False,
        "geometry": geometry, "inputs": data,
        "versions": {"numpy": np.__version__, "scipy": scipy.__version__},
        "section_response": result, "elastic_mesh": fine,
        "elastic_crosscheck": {
            "relative_errors": errors, "mode_relative_changes_8_to_16": mesh_change,
            "relative_error_limit": 1e-5, "mesh_change_limit": 0.001,
            "within_tolerance": max(errors.values()) <= 1e-5 and max(mesh_change) <= 0.001,
            "scope": "Unloaded modes and linear elastic predictions only. Plastic response is not mesh verified.",
        },
    }
