"""Small, conforming linear tetrahedral studies with explicit model-supplied evidence."""
from itertools import combinations
from typing import Annotated, Literal

import numpy as np
import scipy
from pydantic import BaseModel, ConfigDict, Field
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import LinearOperator, onenormest, splu

from tcad.tetra import element, von_mises

# Numerical screening policy for geometric linearization, not a material strain limit.
LINEARIZATION_LIMIT = 0.01

Node = Annotated[int, Field(ge=0)]
Vector = Annotated[list[float], Field(min_length=3, max_length=3)]
Source = Annotated[str, Field(min_length=1, max_length=512)]


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False, str_strip_whitespace=True)


class Material(Strict):
    young_modulus_mpa: float = Field(gt=0)
    poisson_ratio: float = Field(gt=-1, lt=0.49, description="Nearly incompressible materials are unsupported")
    yield_strength_mpa: float = Field(gt=0)


class Support(Strict):
    nodes: list[Node] = Field(min_length=1, max_length=5000)
    axes: Literal["x", "y", "z", "xy", "xz", "yz", "xyz"]


class Load(Strict):
    nodes: list[Node] = Field(min_length=1, max_length=5000)
    total_force_n: Vector = Field(description="Total XYZ force distributed uniformly unless nodal weights are given")
    weights: list[Annotated[float, Field(gt=0)]] | None = Field(
        default=None, min_length=1, max_length=5000, description="Relative tributary areas in node order")


class Provenance(Strict):
    geometry: Source
    material: Source
    supports: Source
    loads: Source


class DisplacementReference(Strict):
    node: Node
    axis: Literal["x", "y", "z"]
    expected_mm: float
    tolerance_mm: float = Field(gt=0)
    kind: Literal["analytical", "measured", "simulated", "assumed"]
    source: Source


class Solid(Strict):
    """One homogeneous solid. State each input source or explicitly label it as an assumption."""
    schema_id: Literal["tcad.solid/1"] = Field(alias="schema")
    nodes_mm: list[Vector] = Field(min_length=4, max_length=5000)
    tetrahedra: list[Annotated[list[Node], Field(min_length=4, max_length=4)]] = Field(
        min_length=1, max_length=25000, description="Four distinct zero-based node indices per tetrahedron")
    material: Material
    supports: list[Support] = Field(min_length=1, max_length=5000)
    loads: list[Load] = Field(min_length=1, max_length=5000)
    provenance: Provenance
    displacement_references: list[DisplacementReference] = Field(default_factory=list, max_length=5000)


def _topology(model: Solid, points: np.ndarray):
    if len(set(map(tuple, model.nodes_mm))) != len(points):
        raise ValueError("Coincident nodes must be merged")
    seen, faces = set(), {}
    adjacent = [set() for _ in model.tetrahedra]
    for index, nodes in enumerate(model.tetrahedra):
        cell = tuple(sorted(nodes))
        if len(set(cell)) != 4 or cell[-1] >= len(points) or cell in seen:
            raise ValueError(f"Invalid or duplicate tetrahedron {index}")
        seen.add(cell)
        for face in combinations(cell, 3):
            a, b, c = points[list(face)]
            opposite = next(n for n in cell if n not in face)
            side = np.dot(np.cross(b - a, c - a), points[opposite] - a)
            if face in faces:
                other, previous = faces[face]
                if previous == 0 or np.sign(side) == np.sign(previous):
                    raise ValueError("Overlapping or non-manifold tetrahedra at a shared face")
                adjacent[index].add(other)
                adjacent[other].add(index)
                faces[face] = (other, 0)
            else:
                faces[face] = (index, side)
    visited, pending = set(), [0]
    while pending:
        i = pending.pop()
        if i not in visited:
            visited.add(i)
            pending.extend(adjacent[i] - visited)
    if len(visited) != len(adjacent) or len(set().union(*seen)) != len(points):
        raise ValueError("Expected one face-connected mesh without unused nodes")


def _check_intersections(vertices: np.ndarray):
    """Sweep bounding boxes, then test face normals and edge cross products for separation."""
    low, high = vertices.min(axis=1), vertices.max(axis=1)
    axis = np.ptp(low, axis=0).argmax()
    order = low[:, axis].argsort()
    ends = np.searchsorted(low[order, axis], high[order, axis])
    edges = np.array(list(combinations(range(4), 2)))
    faces = np.array(list(combinations(range(4), 3)))
    lines = vertices[:, edges[:, 1]] - vertices[:, edges[:, 0]]
    normals = np.cross(vertices[:, faces[:, 1]] - vertices[:, faces[:, 0]],
                       vertices[:, faces[:, 2]] - vertices[:, faces[:, 0]])

    def check(i, j, axes):
        # Project in a local frame. Allow roundoff at a shared vertex, edge or face.
        origin = vertices[i, :1]
        a, b = vertices[i] - origin, vertices[j] - origin
        scale = np.maximum(abs(a).max(axis=(1, 2)), abs(b).max(axis=(1, 2)))
        pa, pb = a @ axes.swapaxes(1, 2), b @ axes.swapaxes(1, 2)
        gap = np.maximum(pa.min(axis=1) - pb.max(axis=1), pb.min(axis=1) - pa.max(axis=1))
        magnitude = abs(axes).max(axis=2)
        tol = 32 * np.finfo(float).eps * scale[:, None] * magnitude
        separated = ((gap >= -tol) & (magnitude > 0)).any(axis=1)
        return i[~separated], j[~separated]

    pending = []
    for k, cell in enumerate(order):
        others = order[k + 1:ends[k]]
        mask = ((low[others] < high[cell]) & (high[others] > low[cell])).all(axis=1)
        pending.extend((cell, other) for other in others[mask])
        if len(pending) < 2048 and k + 1 < len(order):
            continue
        if pending:
            i, j = np.asarray(pending).T
            pending.clear()
            i, j = check(i, j, np.concatenate((normals[i], normals[j]), axis=1))
            if len(i):
                axes = np.cross(lines[i, :, None], lines[j, None, :]).reshape(-1, 36, 3)
                i, j = check(i, j, axes)
                if len(i):
                    raise ValueError(f"Overlapping tetrahedra {i[0]} and {j[0]}")


def _conditions(model: Solid):
    n = len(model.nodes_mm)
    fixed = np.zeros((n, 3), dtype=bool)
    force = np.zeros((n, 3))
    for group in [*model.supports, *model.loads]:
        if max(group.nodes) >= n or len(set(group.nodes)) != len(group.nodes):
            raise ValueError("Invalid or repeated node within a support or load")
        if isinstance(group, Support):
            for axis in group.axes:
                fixed[group.nodes, "xyz".index(axis)] = True
        else:
            for i, axis in enumerate("xyz"):
                if group.total_force_n[i] and fixed[group.nodes, i].all():
                    raise ValueError(f"All {axis} loads act on restrained {axis} degrees of freedom in this group. "
                                     "Review the load path.")
            if group.weights is None:
                force[group.nodes] += np.array(group.total_force_n) / len(group.nodes)
            else:
                if len(group.weights) != len(group.nodes):
                    raise ValueError("Expected one weight per load node")
                weights = np.array(group.weights)
                force[group.nodes] += np.outer(weights / weights.sum(), group.total_force_n)
    if not force[~fixed].any():
        raise ValueError("Expected a nonzero load on an unconstrained degree of freedom")
    for i, axis in enumerate("xyz"):
        loaded = force[:, i] != 0
        if loaded.any() and fixed[loaded, i].all():
            raise ValueError(f"All {axis} loads act on restrained {axis} degrees of freedom. Review the load path.")
    return fixed.ravel(), force.ravel()


def _deformation(points: np.ndarray, cells: np.ndarray, displacements: np.ndarray) -> dict:
    # Edge differences cancel translations. The relative gradient works for either node winding.
    x, u = points[cells], displacements[cells]
    try:
        gradient = np.linalg.solve(x[:, 1:] - x[:, :1], u[:, 1:] - u[:, :1])
        ratio = np.linalg.det(np.eye(3) + gradient)
        # Here gradient is the transpose of the displacement gradient H. The
        # omitted Green-Lagrange term H.T @ H / 2 also detects large rotations.
        quadratic = np.linalg.eigvalsh(gradient @ gradient.swapaxes(1, 2) / 2)
        strain = np.linalg.eigvalsh((gradient + gradient.swapaxes(1, 2)) / 2)
    except (ArithmeticError, np.linalg.LinAlgError) as exc:
        raise ValueError("Cannot resolve deformed tetrahedron geometry") from exc
    if not np.isfinite(ratio).all() or not np.isfinite(strain).all() or not np.isfinite(quadratic).all():
        raise ValueError("Non-finite tetrahedron deformation")
    # Even two axis reversals can have positive volume. Reject nonpositive
    # linearized lengths, allowing for roundoff in the 3D eigensolve.
    precision = 3 * np.finfo(float).eps * np.maximum(1, np.max(np.abs(strain), axis=1))
    invalid = np.flatnonzero((ratio <= 0) | (1 + strain[:, 0] <= precision))
    if invalid.size:
        i = int(invalid[0])
        raise ValueError(f"Tetrahedron {i} inverted, collapsed or has nonpositive linearized stretch "
                         f"(volume ratio {ratio[i]:.6g}, minimum principal strain {strain[i, 0]:.6g})")
    linear = float(np.abs(strain).max())
    omitted = float(quadratic.max())
    return {"min_volume_ratio": float(ratio.min()), "max_abs_principal_strain": linear,
            "max_omitted_strain": omitted, "linearization_limit": LINEARIZATION_LIMIT,
            "within_linearization_limit": omitted <= LINEARIZATION_LIMIT * linear,
            "small_strain_validated": False}


def _solve(model: Solid) -> dict:
    points = np.array(model.nodes_mm)
    material = model.material
    _topology(model, points)
    fixed, force = _conditions(model)
    cells = np.asarray(model.tetrahedra)
    _check_intersections(points[cells])
    indices = (3 * cells[:, :, None] + np.arange(3)).reshape(-1, 12)
    blocks = np.empty((len(cells), 12, 12))
    operators = []
    volume = 0.0
    for i, nodes in enumerate(cells):
        v, local, stress = element(points[nodes], material.young_modulus_mpa, material.poisson_ratio)
        blocks[i] = local
        operators.append((indices[i], stress))
        volume += v
    rows = np.repeat(indices, 12, axis=1)
    cols = np.tile(indices, (1, 12))
    k = coo_matrix((blocks.ravel(), (rows.ravel(), cols.ravel())), shape=(points.size, points.size)).tocsc()
    free = ~fixed
    reduced = k[free, :][:, free]
    try:
        factor = splu(reduced, permc_spec="MMD_AT_PLUS_A")
        inverse = LinearOperator(reduced.shape, matvec=factor.solve, dtype=float,
                                 rmatvec=lambda x: factor.solve(x, trans="T"))
        # One starting vector avoids random probing on repeated runs.
        rcond = 1 / (float(abs(reduced).sum(axis=0).max()) * onenormest(inverse, t=1))
        if not np.isfinite(rcond) or rcond < 1e-12:
            raise ValueError("Underconstrained or ill-conditioned solid")
        u = np.zeros_like(force)
        u[free] = factor.solve(force[free])
    except (RuntimeError, np.linalg.LinAlgError) as exc:
        raise ValueError("Underconstrained or singular solid") from exc

    deformation = _deformation(points, cells, u.reshape(-1, 3))
    residual = k @ u - force
    reactions = np.where(fixed, residual, 0).reshape(-1, 3)
    balance = reactions + force.reshape(-1, 3)
    net_force = balance.sum(axis=0)
    net_moment = np.cross(points - points[0], balance).sum(axis=0)
    scale = np.linalg.norm(force, 1)
    error = max(np.linalg.norm(residual[free]), np.linalg.norm(net_force),
                np.linalg.norm(net_moment) / np.linalg.norm(np.ptp(points, axis=0))) / scale
    stresses = [op @ u[dofs] for dofs, op in operators]
    equivalent = [von_mises(s) for s in stresses]
    peak = max(equivalent)
    comparisons = []
    for ref in model.displacement_references:
        if ref.node >= len(points):
            raise ValueError("Invalid displacement reference node")
        index = 3 * ref.node + "xyz".index(ref.axis)
        if fixed[index]:
            raise ValueError("Cannot validate a prescribed displacement")
        predicted = float(u[index])
        delta = predicted - ref.expected_mm
        comparisons.append({**ref.model_dump(), "predicted_mm": predicted, "residual_mm": delta,
                            "within_tolerance": abs(delta) <= ref.tolerance_mm})
    return {
        "schema": "tcad.solid-result/1", "engineering_verification": False,
        "versions": {"numpy": np.__version__, "scipy": scipy.__version__},
        "provenance": model.provenance.model_dump(), "material": material.model_dump(),
        "displacement_comparisons": comparisons,
        "volume_mm3": volume, "displacements_mm": u.reshape(-1, 3).tolist(),
        "support_reactions_n": reactions.tolist(),
        "stress_order": ["xx", "yy", "zz", "xy", "yz", "zx"],
        "element_stresses_mpa": np.asarray(stresses).tolist(), "von_mises_mpa": equivalent,
        "peak_element": int(np.argmax(equivalent)), "max_von_mises_mpa": peak,
        "yield_screen": "at_or_above_yield" if peak >= material.yield_strength_mpa else "below_yield",
        "elastic_crosscheck": {"relative_equilibrium_error": float(error), "limit": 1e-8,
                               "deformation": deformation,
                               "within_tolerance": bool(error <= 1e-8), "reciprocal_condition": rcond,
                               "force_imbalance_n": net_force.tolist(), "moment_imbalance_n_mm": net_moment.tolist()},
        "assumptions": ["Linear elastic, isotropic, small displacement. No contact or plastic redistribution.",
                        "The omitted quadratic strain must stay within 1% of peak linear strain. This screens kinematics only.",
                        "Supplied mesh, material, loads and restraints are unverified. Check mesh convergence separately."],
    }


def analyze(data: dict) -> dict:
    model = Solid.model_validate(data)
    with np.errstate(over="raise", invalid="raise", divide="raise"):
        return _solve(model)
