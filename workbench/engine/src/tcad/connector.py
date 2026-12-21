"""Rectangular connector access and scoped relocation checks."""

from __future__ import annotations

from math import dist
from typing import TYPE_CHECKING

from build123d import Box, GeomType, Pos

from tcad.access import check_insertion
from tcad.port_wall import check_port_wall
from tcad.schema import Connector, DesignTree, Insertion, Requirement

if TYPE_CHECKING:
    from tcad.pipeline import Built


def _prism(port: Connector, transverse, length):
    axis = "xyz".index(port.entry[1])
    center = list(port.center_mm)
    center[axis] += length / 2 if port.entry[0] == "-" else -length / 2
    size = list(transverse)
    size.insert(axis, length)
    return center, size


def _boundary(part):
    # Canonicalize straight edges after filling the declared opening. A change
    # elsewhere, even another same-volume cut, must change the baseline.
    def point(vertex):
        return tuple(round(v, 6) + 0.0 for v in vertex)

    faces = []
    for face in part.faces():
        if face.geom_type != GeomType.PLANE:
            return None
        edges = []
        for edge in face.edges():
            if edge.geom_type != GeomType.LINE:
                return None
            edges.append(sorted(point(v) for v in edge.vertices()))
        faces.append(sorted(edges))
    return sorted(faces)


def _surroundings(tree: DesignTree, built: dict[str, Built], requirement: Requirement):
    from tcad.pipeline import fingerprint

    port = requirement.connector
    center, size = _prism(port, port.opening_mm, port.depth_mm)
    design = tree.spec.model_dump(mode="json")
    for row in design["requirements"]:
        if row["id"] == requirement.id:
            del row["connector"]["center_mm"]
    geometry = {}
    for key, item in built.items():
        if item.part is None:
            continue
        shape = item.placed()
        if key == port.receiver:
            shape = (shape + Pos(*center) * Box(*size)).clean()
        boundary = _boundary(shape)
        if not boundary:
            return None
        geometry[key] = boundary
    return fingerprint({"design": design, "parts": geometry,
                        "subsystems": [node.spec.model_dump(mode="json") for node in tree.walk()]})


def check_connector(requirement: Requirement, tree: DesignTree, built: dict[str, Built]) -> dict:
    port = requirement.connector
    assert port is not None
    center, size = _prism(port, port.plug_mm, port.reach_mm)
    probe = Insertion(receiver=port.receiver, entry=port.entry, center_mm=tuple(center),
                      size_mm=tuple(size), side_clearance_mm=port.clearance_mm, headroom_mm=0)
    row = check_insertion(Requirement(id=requirement.id, statement=requirement.statement,
                                     metric="insertion_overlap_mm3", max=0, insertion=probe), built)
    part = built[port.receiver].placed() if port.receiver in built else None
    wall, detail = ("not_checked", "Missing connector receiver")
    if part is not None:
        wall, detail = check_port_wall(part, port.center_mm, port.entry, port.opening_mm,
                                       port.depth_mm, port.min_wall_mm)
    evidence = row["evidence"]
    evidence.update(connector=port.model_dump(mode="json"), access_status=row["status"],
                    wall_status=wall, wall_detail=detail)
    row["detail"] = f"Plug: {row['detail']}. {detail}"
    if wall == "fail" or row["status"] == "pass":
        row["status"] = wall
    if row["status"] == "pass":
        try:
            evidence["surroundings_sha256"] = _surroundings(tree, built, requirement)
        except (RuntimeError, ValueError, ArithmeticError):
            evidence["surroundings_sha256"] = None
    return row


def uncovered_windows(tree: DesignTree, built: dict[str, Built]) -> list[str]:
    """Pair matching exterior and interior rims on the side walls of payload receivers."""
    ports = [req.connector for req in tree.spec.requirements if req.connector]
    entries = {}
    for req in tree.spec.requirements:
        if req.insertion:
            entries.setdefault(req.insertion.receiver, set()).add("xyz".index(req.insertion.entry[1]))
    issues = []
    for name, directions in entries.items():
        part = built[name].placed() if name in built else None
        if part is None:
            continue
        try:
            for entry, center, size in _side_windows(part, directions):
                if any(port.receiver == name and port.entry == entry and dist(center, port.center_mm) < 1e-6
                       for port in ports):
                    continue
                issues.append(f"{name} has an unchecked {size[0]:g} x {size[1]:g} mm through-opening "
                              f"on {entry} at {center} mm. Declare connector access and wall requirements.")
        except (ValueError, RuntimeError, ArithmeticError) as error:
            issues.append(f"Could not review rectangular openings on {name}: {error}")
    return issues


def _side_windows(part, directions):
    from tcad.pipeline import _box

    bounds = _box(part.wrapped)
    rims = {}
    for face in part.faces():
        if face.geom_type != GeomType.PLANE:
            continue
        normal = tuple(face.normal_at())
        axis = max(range(3), key=lambda i: abs(normal[i]))
        if abs(normal[axis]) < 1 - 1e-9 or directions == {axis}:
            continue
        for wire in face.inner_wires():
            edges = wire.edges()
            if len(edges) != 4 or any(edge.geom_type != GeomType.LINE or
                                      max(map(abs, edge.tangent_at())) < 1 - 1e-9 for edge in edges):
                continue
            low, high = _box(wire.wrapped)
            center = tuple(round((a + b) / 2, 6) for a, b in zip(low, high))
            size = tuple(round(high[i] - low[i], 6) for i in range(3) if i != axis)
            key = axis, tuple(center[i] for i in range(3) if i != axis), size
            rims.setdefault(key, []).append((center, 1 if normal[axis] > 0 else -1))
    for (axis, _, size), group in rims.items():
        for center, sign in group:
            if abs(center[axis] - bounds[int(sign > 0)][axis]) > 1e-6:
                continue
            depths = [sign * (center[axis] - other[axis]) for other, side in group if side == -sign]
            if not depths or min(depths) <= 0:
                continue
            depth = min(depths)
            mid = list(center)
            mid[axis] -= sign * depth / 2
            dimensions = list(size)
            dimensions.insert(axis, depth)
            common = part & (Pos(*mid) * Box(*dimensions))
            if common is None or not common.solids():
                yield ("+" if sign > 0 else "-") + "xyz"[axis], center, size
