"""Map a STEP study to the same explicit mesh and point loads used by supplied studies."""
from itertools import combinations
from pathlib import Path
from typing import Literal

import numpy as np
from pydantic import Field

from tcad.solid import Material, Provenance, Strict, Vector

Face = Literal["x_min", "x_max", "y_min", "y_max", "z_min", "z_max"]


class FaceSupport(Strict):
    face: Face
    axes: Literal["x", "y", "z", "xy", "xz", "yz", "xyz"]


class FaceForce(Strict):
    face: Face
    total_force_n: Vector = Field(description="Total XYZ force distributed uniformly per unit surface area")


class StepStudy(Strict):
    """Select all exterior triangles on an axis-aligned bounding plane."""
    schema_id: Literal["tcad.step-solid/1"] = Field(alias="schema")
    size_mm: float = Field(gt=0)
    material: Material
    supports: list[FaceSupport] = Field(min_length=1, max_length=6)
    loads: list[FaceForce] = Field(min_length=1, max_length=6)
    provenance: Provenance


def _weights(points, triangles, face):
    axis = "xyz".index(face[0])
    coord = points[:, axis]
    bound = coord.min() if face.endswith("min") else coord.max()
    selected = np.abs(coord - bound) <= max(1e-7, np.ptp(coord) * 1e-9)
    vertices = triangles[selected[triangles].all(axis=1)]
    if not len(vertices):
        raise ValueError(f"No flat exterior triangles on {face}. Use a supplied mesh for other boundaries")
    a, b, c = points[vertices].transpose(1, 0, 2)
    areas = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
    weights = np.zeros(len(points))
    np.add.at(weights, vertices.ravel(), np.repeat(areas / 3, 3))
    return weights


def prepare(data: dict, step: Path) -> tuple[dict, dict]:
    study = StepStudy.model_validate(data)
    # Check before nodal assembly. Adjacent faces can legitimately share restrained edge nodes.
    for load in study.loads:
        for support in study.supports:
            if support.face != load.face:
                continue
            for axis in support.axes:
                if load.total_force_n["xyz".index(axis)]:
                    raise ValueError(f"Load on {load.face} acts along restrained {axis}. "
                                     "The support takes that component directly. Review the load path.")
    from tcad.step_mesh import mesh

    meta = mesh(step, study.size_mm)
    points = np.array(meta.pop("nodes_mm"))
    cells = meta.pop("tetrahedra")
    faces = set()
    for cell in cells:
        faces.symmetric_difference_update(combinations(sorted(cell), 3))
    triangles = np.array(sorted(faces))
    selected = {face: _weights(points, triangles, face)
                for face in sorted({group.face for group in [*study.supports, *study.loads]})}
    supports = [{"nodes": np.flatnonzero(selected[s.face]).tolist(), "axes": s.axes} for s in study.supports]
    # Preserve each face as a single group so the mesh replay can distinguish
    # restrained shared edges from an entirely restrained load.
    loads = []
    for load in study.loads:
        weights = selected[load.face]
        nodes = np.flatnonzero(weights)
        loads.append({"nodes": nodes.tolist(), "weights": weights[nodes].tolist(),
                      "total_force_n": load.total_force_n})
    meta.update(size_mm=study.size_mm, nodes=len(points), elements=len(cells),
                face_areas_mm2={key: float(w.sum()) for key, w in selected.items()})
    return {"schema": "tcad.solid/1", "nodes_mm": points.tolist(), "tetrahedra": cells,
            "material": study.material.model_dump(), "provenance": study.provenance.model_dump(),
            "supports": supports, "loads": loads}, meta
