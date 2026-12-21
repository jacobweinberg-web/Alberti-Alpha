"""Static vertical reactions between disconnected parts in the assembled pose."""

from __future__ import annotations

from functools import cache
from itertools import combinations
from math import fsum

from build123d import GeomType, Pos


def _groups(keys, connections):
    # A declared resting connection has its own local support check. A bolt
    # pattern alone only aligns two faces, without installing a fastener.
    neighbours = {key: set() for key in keys}
    for c in connections:
        if c.put or c.fasten or c.hinge or c.slide:
            a, b = c.pieces
            neighbours[a].add(b)
            neighbours[b].add(a)
    owner = {}
    for key in keys:
        if key in owner:
            continue
        pending = [key]
        while pending:
            member = pending.pop()
            if member not in owner:
                owner[member] = key
                pending.extend(neighbours[member])
    return owner


def _patches(built, owner, boxes, tolerance):
    from tcad.pipeline import _box_gap, _hull

    @cache
    def placed(key):
        item = built[key]
        return item.world * item.assembled()

    @cache
    def planes(key):
        return [(face, face.normal_at().Z, face.center().Z) for face in placed(key).faces()
                if face.geom_type == GeomType.PLANE and abs(face.normal_at().Z) > 1 - 1e-10]

    for a, b in combinations(boxes, 2):
        if owner[a] == owner[b] or _box_gap(boxes[a], boxes[b]) > tolerance:
            continue
        shared = False
        for first, normal, z in planes(a):
            for second, other, height in planes(b):
                if normal * other >= 0 or abs(z - height) > tolerance:
                    continue
                common = first & second.moved(Pos(Z=z - height))
                if common is None or common.area <= 1e-9:
                    continue
                patch = _hull([(v.X, v.Y) for v in common.tessellate(0.05)[0]])
                above, below = (b, a) if normal > 0 else (a, b)
                shared = True
                yield owner[above], owner[below], patch
        if not shared and placed(a).distance_to(placed(b)) <= tolerance:
            # Side, edge or curved contact may require nonvertical reactions.
            raise ValueError("Unsupported contact geometry")


def _equilibrium(weights, patches):
    """A vertical reaction at each corner spans all centers of pressure of a patch."""
    import numpy as np
    from scipy.optimize import linprog
    from scipy.sparse import coo_matrix, hstack

    # Three rows per group. Normalize vertical force by its own weight and
    # take moments about its own center to avoid large world coordinates.
    rows = {key: 3 * index for index, key in enumerate(weights)}
    columns, equations, values = [], [], []
    count = 0
    for above, below, points in patches:
        scale = weights[above][0] if below is None else min(weights[above][0], weights[below][0])
        for x, y in points:
            for key, sign in ((above, 1), (below, -1)):
                if key is None:
                    continue
                mass, cx, cy = weights[key]
                for offset, factor in enumerate((1, x - cx, y - cy)):
                    columns.append(count)
                    equations.append(rows[key] + offset)
                    values.append(sign * scale / mass * factor)
            count += 1
    matrix = coo_matrix((values, (equations, columns)), shape=(3 * len(rows), count))
    load = np.zeros(matrix.shape[0])
    load[::3] = 1
    # Maximize the minimum pressure coefficient t via r_i = residual_i + t.
    # A solution on the boundary alone has no proven stability margin.
    system = hstack((matrix, matrix.sum(axis=1)))
    cost = np.zeros(count + 1)
    cost[-1] = -1
    solution = linprog(cost, A_eq=system, b_eq=load, method="highs")
    if solution.status == 2:
        return "fail", "No compressive reaction balances each separate part on its horizontal supports"
    if (not solution.success or solution.x[-1] <= 1e-7
            or not np.all(np.abs(system @ solution.x - load) <= 1e-8)):
        return "not_checked", "Could not resolve a positive balance margin at each supporting contact"
    return None


def independent_balance(spec, built, boxes, floor, weights, loads, moving):
    """Check that independent assemblies can transfer their own weight to the floor."""
    from tcad.pipeline import _BALANCE_MARGIN_MM, _FLOOR_TOUCH_MM, _hull, _inside_by

    owner = _groups(built, spec.connections)
    groups = {}
    for piece, (mass, center) in weights.items():
        groups.setdefault(owner[piece], []).append((mass, center))
    if len(groups) <= 1:
        return None
    if spec.gear_train or spec.transmission or spec.shaft_network:
        return "not_checked", "Verify support of the separate shafts and transmission components"
    if moving:
        return "not_checked", "Cannot bound independent support reactions throughout joint motion"
    for piece, mass, center in loads:
        groups[owner[piece]].append((mass, center))
    centers = {}
    patches = []
    unsupported = []
    for key, points in groups.items():
        mass = fsum(m for m, _ in points)
        if mass <= 0:
            return "not_checked", f"Unknown mass for support of {key}"
        x, y = (fsum(m * p[i] for m, p in points) / mass for i in (0, 1))
        centers[key] = (mass, x, y)
        hull = _hull([p for part, contacts in floor.items() if owner[part] == key for p in contacts])
        if hull:
            patches.append((key, None, hull))
        if _inside_by(hull, (x, y)) <= _BALANCE_MARGIN_MM:
            unsupported.append(key)
    if not unsupported:
        return None
    try:
        patches.extend(_patches(built, owner, boxes, _FLOOR_TOUCH_MM))
        for key in unsupported:
            upward = _hull([p for above, _, patch in patches if above == key for p in patch])
            if len(upward) < 3:
                return "fail", f"{key} has no stable horizontal support. Check its placement or restraint."
            if not any(below == key for _, below, _ in patches):
                margin = _inside_by(upward, centers[key][1:])
                if margin <= _BALANCE_MARGIN_MM:
                    return "fail", f"{key} tips on its own supports (balance margin {margin:.4g} mm)"
        return _equilibrium(centers, patches)
    except (RuntimeError, ValueError, ArithmeticError):
        return "not_checked", "Could not resolve independent supporting contacts"
