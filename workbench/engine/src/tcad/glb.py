"""A minimal binary glTF writer.

Every face is its own node, and its entity record travels in the node's `extras`, so a
viewer's raycast hit carries the stable ID without a lookup table. A fastener is one node under
its piece's, with no face record; fasteners of one kind and size share a mesh.
"""

from __future__ import annotations

import json
import re
import struct
from array import array
from dataclasses import dataclass, field
from pathlib import Path

_FLOAT = 5126
_UNSIGNED_INT = 5125
_ARRAY_BUFFER = 34962
_ELEMENT_ARRAY_BUFFER = 34963

# CAD models are Z-up; glTF is Y-up.
_Z_UP_TO_Y_UP = [-0.7071067811865476, 0.0, 0.0, 0.7071067811865476]

_VARIANTS = "KHR_materials_variants"
# Illustrative finishes in linear RGB, metallic and roughness. These never supply physical properties.
_FINISHES = (
    ("rubber", r"rubber|silicone|tpu|tpe", (0.025, 0.029, 0.035), 0.0, 0.82),
    ("plastic", r"nylon|pa\d*|pom|acetal|delrin", (0.72, 0.66, 0.53), 0.0, 0.43),
    ("plastic", r"abs|asa|plastic|hips", (0.08, 0.12, 0.16), 0.0, 0.35),
    ("plastic", r"pla|petg?|pc|polycarbonate|resin|acrylic", (0.69, 0.73, 0.75), 0.0, 0.47),
    ("metal", r"alumini?um|al6061|al7075", (0.75, 0.80, 0.86), 0.91, 0.32),
    ("metal", r"stainless|inox", (0.59, 0.64, 0.68), 0.94, 0.25),
    ("metal", r"steel|iron|titanium|metal", (0.37, 0.42, 0.47), 0.89, 0.36),
    ("metal", r"brass", (0.86, 0.55, 0.18), 0.92, 0.29),
    ("metal", r"bronze", (0.58, 0.29, 0.10), 0.88, 0.37),
    ("metal", r"copper", (0.86, 0.37, 0.22), 0.93, 0.27),
    ("wood", r"walnut|mahogany|teak", (0.30, 0.105, 0.042), 0.0, 0.48),
    ("wood", r"wood|hardwood|softwood|plywood|oak|birch|maple|pine|beech|bamboo|mdf", (0.65, 0.36, 0.14), 0.0, 0.56),
)


def _add_material_variants(document: dict, names: dict[int, str]) -> None:
    """Leave inspection colors as the default. All faces of a piece share its optional finish."""
    variants = {}
    for name in dict.fromkeys(names.values()):
        for surface, pattern, color, metallic, roughness in _FINISHES:
            if not re.search(rf"\b(?:{pattern})\b", name, re.IGNORECASE):
                continue
            if surface == "plastic" and re.search(r"\bblack\b", name, re.IGNORECASE):
                color = (0.016, 0.019, 0.024)
            variants[name] = len(document["materials"])
            document["materials"].append({
                "name": name,
                "extras": {"surface": surface},
                "pbrMetallicRoughness": {
                    "baseColorFactor": [*color, 1.0],
                    "metallicFactor": metallic,
                    "roughnessFactor": roughness,
                },
            })
            break
    if not variants:
        return
    document["extensionsUsed"] = [_VARIANTS]
    document["extensions"] = {_VARIANTS: {"variants": [{"name": "Materials"}]}}
    for mesh in document["meshes"]:
        primitive = mesh["primitives"][0]
        name = names.get(primitive["material"])
        if name in variants:
            primitive["extensions"] = {_VARIANTS: {"mappings": [{"material": variants[name], "variants": [0]}]}}


@dataclass
class FaceMesh:
    positions: list[tuple[float, float, float]]
    triangles: list[tuple[int, int, int]]
    extras: dict


@dataclass(eq=False)
class Mesh:
    positions: list[tuple[float, float, float]]
    triangles: list[tuple[int, int, int]]


@dataclass
class HardwareNode:
    name: str
    # In the piece's frame, column-major 4x4.
    matrix: list[float]
    mesh: Mesh
    extras: dict


@dataclass
class PartMesh:
    name: str
    # Column-major 4x4, as glTF stores it.
    matrix: list[float]
    color: tuple[float, float, float]
    extras: dict
    faces: list[FaceMesh] = field(default_factory=list)
    hardware: list[HardwareNode] = field(default_factory=list)


def _pad(data: bytes, filler: bytes) -> bytes:
    return data + filler * (-len(data) % 4)


def write_glb(path: Path, parts: list[PartMesh], extras: dict) -> None:
    binary = bytearray()
    buffer_views: list[dict] = []
    accessors: list[dict] = []
    meshes: list[dict] = []
    materials: list[dict] = []
    nodes: list[dict] = [{"name": "design", "rotation": _Z_UP_TO_Y_UP, "children": []}]

    def add_view(data: bytes, target: int) -> int:
        offset = len(binary)
        binary.extend(_pad(data, b"\x00"))
        buffer_views.append({"buffer": 0, "byteOffset": offset, "byteLength": len(data), "target": target})
        return len(buffer_views) - 1

    def add_mesh(positions: list[tuple[float, float, float]], triangles: list[tuple[int, int, int]], material: int) -> int:
        flat = [coordinate for position in positions for coordinate in position]
        position_view = add_view(array("f", flat).tobytes(), _ARRAY_BUFFER)
        accessors.append(
            {
                "bufferView": position_view,
                "componentType": _FLOAT,
                "count": len(positions),
                "type": "VEC3",
                "min": [min(flat[axis::3]) for axis in range(3)],
                "max": [max(flat[axis::3]) for axis in range(3)],
            }
        )
        indices = [index for triangle in triangles for index in triangle]
        index_view = add_view(array("I", indices).tobytes(), _ELEMENT_ARRAY_BUFFER)
        accessors.append({"bufferView": index_view, "componentType": _UNSIGNED_INT, "count": len(indices), "type": "SCALAR"})
        meshes.append({"primitives": [{"attributes": {"POSITION": len(accessors) - 2}, "indices": len(accessors) - 1, "material": material}]})
        return len(meshes) - 1

    shared: dict[Mesh, int] = {}
    metal: int | None = None
    material_names: dict[int, str] = {}

    for part in parts:
        materials.append(
            {
                "name": part.name,
                "pbrMetallicRoughness": {
                    "baseColorFactor": [*part.color, 1.0],
                    "metallicFactor": 0.1,
                    "roughnessFactor": 0.6,
                },
            }
        )
        material = len(materials) - 1
        if part.faces and isinstance(name := part.extras.get("material_name"), str):
            material_names[material] = name
        part_node: dict = {"name": part.name, "matrix": part.matrix, "extras": part.extras, "children": []}
        nodes.append(part_node)
        nodes[0]["children"].append(len(nodes) - 1)

        for face in part.faces:
            if not face.triangles:
                continue
            nodes.append({"name": face.extras["id"], "mesh": add_mesh(face.positions, face.triangles, material), "extras": face.extras})
            part_node["children"].append(len(nodes) - 1)

        for fastener in part.hardware:
            if metal is None:
                materials.append(
                    {"name": "hardware", "pbrMetallicRoughness": {"baseColorFactor": [0.62, 0.64, 0.67, 1.0], "metallicFactor": 0.7, "roughnessFactor": 0.4}}
                )
                metal = len(materials) - 1
            if fastener.mesh not in shared:
                shared[fastener.mesh] = add_mesh(fastener.mesh.positions, fastener.mesh.triangles, metal)
            nodes.append({"name": fastener.name, "matrix": fastener.matrix, "mesh": shared[fastener.mesh], "extras": fastener.extras})
            part_node["children"].append(len(nodes) - 1)

    document = {
        "asset": {"version": "2.0", "generator": "tcad-engine", "extras": extras},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{"byteLength": len(binary)}],
    }
    _add_material_variants(document, material_names)
    json_chunk = _pad(json.dumps(document, separators=(",", ":")).encode("utf-8"), b" ")
    bin_chunk = bytes(binary)
    total = 12 + 8 + len(json_chunk) + 8 + len(bin_chunk)

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as out:
        out.write(struct.pack("<4sII", b"glTF", 2, total))
        out.write(struct.pack("<I4s", len(json_chunk), b"JSON"))
        out.write(json_chunk)
        out.write(struct.pack("<I4s", len(bin_chunk), b"BIN\x00"))
        out.write(bin_chunk)
