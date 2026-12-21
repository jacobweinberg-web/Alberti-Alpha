"""Orthographic inspection plates drawn from TCAD's exported triangle mesh, in CAD axes."""
from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
import struct

import numpy as np
from PIL import Image

_SIZE = 800
_ISO = (1, -1.45, 1)
_VIEWS = {
    "isometric": _ISO, "front": (0, -1, 0), "back": (0, 1, 0),
    "left": (-1, 0, 0), "right": (1, 0, 0), "top": (0, 0, 1), "bottom": (0, 0, -1),
}
REQUIRED_VIEWS = {name + ".png" for name in (*_VIEWS, "silhouette", "exploded", "transparent", "section")}


@dataclass
class _Scene:
    triangles: np.ndarray
    parts: np.ndarray
    colors: np.ndarray
    centers: np.ndarray
    pieces: dict[int, str]
    details: list


def _load(path, transforms):
    # glb.write_glb emits one matrix per piece and optionally one per fastener.
    # Skip the root rotation, which only converts CAD Z-up to viewer Y-up.
    if path.stat().st_size > 64 << 20:
        raise ValueError("Inspection mesh exceeds 64 MiB")
    data = path.read_bytes()
    magic, version, length, size, kind = struct.unpack_from("<4sIII4s", data)
    if (magic, version, length, kind) != (b"glTF", 2, len(data), b"JSON"):
        raise ValueError("Expected a TCAD GLB")
    doc = json.loads(data[20:20+size])
    if doc["asset"].get("generator") != "tcad-engine":
        raise ValueError("Inspection requires TCAD's own mesh layout")
    binary = memoryview(data)[28+size:]

    def read(i, dtype):
        acc = doc["accessors"][i]
        view = doc["bufferViews"][acc["bufferView"]]
        return np.frombuffer(binary, dtype, acc["count"] * (3 if dtype == "<f4" else 1), view["byteOffset"])

    chunks, ids, colors, centers, details = [], [], [], [], []
    pieces = {}
    count = 0
    nodes = doc["nodes"]
    missing = set(transforms)
    for i in nodes[0]["children"]:
        node = nodes[i]
        name = node["name"]
        world = np.asarray(node["matrix"], float).reshape(4, 4).T
        if name in transforms:
            world = np.asarray(transforms[name], float).reshape(4, 4).T @ world
            missing.discard(name)
        groups = [[]]
        for j in node["children"]:
            child = nodes[j]
            prim = doc["meshes"][child["mesh"]]["primitives"][0]
            idx = read(prim["indices"], "<u4").reshape(-1, 3)
            count += len(idx)
            if count > 250_000:
                raise ValueError("Inspection exceeds 250,000 triangles")
            vertices = read(prim["attributes"]["POSITION"], "<f4").reshape(-1, 3)
            pose = world
            group = groups[0]
            if "matrix" in child:
                pose = world @ np.asarray(child["matrix"]).reshape(4, 4).T
                group = []
                groups.append(group)
            xyz = vertices[idx] @ pose[:3, :3].T + pose[:3, 3]
            group.append((xyz, prim["material"]))
        for group in groups:
            if not group:
                continue
            tris = np.concatenate([t for t, _ in group])
            low, high = tris.min((0, 1)), tris.max((0, 1))
            center = (low + high) / 2
            if group is groups[0]:
                pieces[len(centers)] = name
            if group is not groups[0] or any(word in name.lower() for word in ("screw", "bolt", "collar", "bearing", "coupler")):
                details.append((center, np.max(high - low) * 2.4))
            material = doc["materials"][group[0][1]]["pbrMetallicRoughness"]
            colors.append(material["baseColorFactor"][:3])
            ids.append(np.full(len(tris), len(centers), np.int32))
            centers.append(center)
            chunks.append(tris)
    if missing or not chunks:
        raise ValueError("Missing posed component or empty inspection mesh")
    triangles = np.concatenate(chunks)
    if not np.isfinite(triangles).all() or np.max(np.abs(triangles)) > 1e12:
        raise ValueError("Invalid mesh coordinates")
    for joint in doc["asset"].get("extras", {}).get("joints", []):
        if "origin_mm" in joint:
            details.append((np.asarray(joint["origin_mm"]), 0))
    return _Scene(triangles, np.concatenate(ids), np.asarray(colors), np.asarray(centers), pieces, details)


def _pixels(tris):
    """Vectorize over horizontal scanlines, then over their covered pixels."""
    a, b, c = tris.transpose(1, 0, 2)
    start = np.clip(np.ceil(tris[:, :, 1].min(1)), 0, _SIZE).astype(int)
    end = np.clip(np.ceil(tris[:, :, 1].max(1)), 0, _SIZE).astype(int)
    counts = end - start
    if counts.sum() > 2_000_000:
        raise ValueError("Inspection scanline budget exceeded")
    tri = np.repeat(np.arange(len(tris)), counts)
    y = np.arange(len(tri)) + (end - counts.cumsum())[tri]
    left, right = np.full(len(tri), np.inf), np.full(len(tri), -np.inf)
    for p, q in ((a, b), (b, c), (c, a)):
        above = p[:, 1][tri] > y
        other = q[:, 1][tri] > y
        crossing = above != other
        i = tri[crossing]
        t = (y[crossing] - p[i, 1]) / (q[i, 1] - p[i, 1])
        x = p[i, 0] + t * (q[i, 0] - p[i, 0])
        left[crossing] = np.minimum(left[crossing], x)
        right[crossing] = np.maximum(right[crossing], x)
    lo = np.clip(np.ceil(left), 0, _SIZE).astype(int)
    hi = np.clip(np.ceil(right), 0, _SIZE).astype(int)
    spans = np.maximum(hi - lo, 0)
    if spans.sum() > 8_000_000:
        raise ValueError("Inspection pixel budget exceeded")
    row = np.repeat(np.arange(len(y)), spans)
    x = np.arange(len(row)) + (hi - spans.cumsum())[row]
    return tri[row], y[row], x


def _draw(scene, direction, mode="", detail=None, *, seen=None, silhouettes=None):
    forward = np.array(direction) / np.linalg.norm(direction)
    up = np.array((0, 1, 0) if abs(forward[2]) == 1 else (0, 0, 1))
    right = np.cross(up, forward)
    right /= np.linalg.norm(right)
    basis = np.column_stack((right, np.cross(right, forward), forward))
    tris = scene.triangles @ basis
    if mode == "exploded":
        centers = scene.centers @ basis
        offsets = (centers - centers.mean(0)) * 0.85
        tris += offsets[scene.parts, None, :]
    low, high = tris.min((0, 1)), tris.max((0, 1))
    center, width = (low + high) / 2, max(high[:2] - low[:2]) * 1.11
    if detail is not None:
        center, width = detail[0] @ basis, detail[1]
    if width <= 0 or not np.isfinite(width) or not np.isfinite(center).all():
        raise ValueError("No finite inspection bounds")
    tris = (tris - center) * (_SIZE / width) + (_SIZE / 2 - 0.5)
    a, b, c = tris.transpose(1, 0, 2)
    normals = np.cross(c - a, b - a)
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-15)
    valid = (np.abs(normals[:, 2]) if mode == "section" else normals[:, 2]) > 1e-9
    tris, normals, parts = tris[valid], normals[valid], scene.parts[valid]
    t, y, x = _pixels(tris)
    at = y * _SIZE + x
    origin = tris[:, 0]
    slopes = normals[:, :2] / normals[:, 2:3]
    depth = origin[t, 2] - slopes[t, 0] * (x - origin[t, 0]) - slopes[t, 1] * (y - origin[t, 1])
    size = _SIZE**2
    light = 0.61 + 0.54 * np.maximum(0, normals @ (-0.38, -0.65, 0.65))
    if mode == "section":
        # Sum oriented crossings in front of the plane. A nonzero winding
        # number means the ray is inside a solid at the section.
        mask = depth > (_SIZE / 2 - 0.5)
        winding = np.bincount(at[mask], weights=np.sign(normals[t[mask], 2]), minlength=size)
        keep = mask & (winding[at] != 0)
        t, at, depth = t[keep], at[keep], -depth[keep]
        light[:] = 1.04
    z = np.full(size, -np.inf)
    np.maximum.at(z, at, depth)
    visible = depth == z[at]
    index = np.full(size, -1, dtype=int)
    index[at[visible]] = t[visible]
    hit = index >= 0
    rgb = np.full((size, 3), (241, 245, 249), dtype=float)
    ids = index[hit]
    if seen is not None:
        seen[parts[ids]] = True
    if silhouettes is not None:
        silhouettes[direction] = width, Image.fromarray(hit.reshape(_SIZE, _SIZE)).convert("L")
    rgb[hit] = 230 * scene.colors[parts[ids]] * light[ids, None]
    if mode == "transparent":
        weights = np.bincount(at, minlength=size)[hit]
        for channel in range(3):
            colors = scene.colors[parts, channel] * light
            total = np.bincount(at, weights=colors[t], minlength=size)
            rgb[hit, channel] = 220 * total[hit] / weights + 32
    labels = np.full(size, -1)
    labels[hit] = parts[ids]
    grid = labels.reshape(_SIZE, _SIZE)
    edge = np.zeros_like(grid, bool)
    edge[1:] |= grid[1:] != grid[:-1]
    edge[:, 1:] |= grid[:, 1:] != grid[:, :-1]
    if mode not in ("section", "transparent"):
        # A blind socket's floor can have exactly the rim's color. Test the
        # depth step against both local slopes so a tilted face stays smooth.
        faces = index.reshape(_SIZE, _SIZE)
        for axis, stride in ((0, 1), (1, _SIZE)):
            a, b = ((faces[:, :-1], faces[:, 1:]) if axis == 0 else (faces[:-1], faces[1:]))
            y, x = np.nonzero((a != b) & (a >= 0) & (b >= 0))
            i = y * _SIZE + x
            dz = z[i + stride] - z[i]
            start = dz + slopes[a[y, x], axis]
            end = dz + slopes[b[y, x], axis]
            gap = ((start > 0.5) & (end > 0.5)) | ((start < -0.5) & (end < -0.5))
            edge.ravel()[i[gap] + stride] = True
    rgb[edge.ravel()] *= 0.42
    return Image.fromarray(rgb.clip(0, 255).astype("uint8").reshape(_SIZE, _SIZE, 3))


def render_pose(glb: Path, out: Path, transforms: dict[str, list[float]]) -> None:
    """Apply column-major relative world transforms to a single inspection pose."""
    _draw(_load(glb, transforms), _ISO).save(out, format="PNG")


def render_side_section(glb: Path, out: Path, x_mm: float) -> None:
    """Cut through a specific axis when the standard front section misses a keeper."""
    scene = _load(glb, {})
    low, high = scene.triangles.min((0, 1)), scene.triangles.max((0, 1))
    center = (low + high) / 2
    center[0] = x_mm
    detail = (center, max((high - low)[1:]) * 1.11)
    _draw(scene, _VIEWS["right"], "section", detail).save(out, format="PNG")


def _silhouette(masks):
    # The assembled views fit each projection independently. Put both masks back
    # on a common scale so a shallow part cannot look as deep as it is wide.
    size = 512
    plate = Image.new("L", (2 * size, size), 248)
    span = max(width for width, _ in masks.values())
    for i, name in enumerate(("front", "right")):
        width, mask = masks[_VIEWS[name]]
        side = max(1, round(size * width / span))
        y = (size - side) // 2
        x = i * size + y
        plate.paste(32, (x, y, x + side, y + side), mask.resize((side, side), Image.Resampling.LANCZOS))
    return plate


def render(glb: Path, out: Path) -> tuple[list[str], dict]:
    scene = _load(glb, {})
    files = []

    def save(name, image):
        filename = name + ".png"
        image.save(out / filename)
        files.append(filename)

    masks = {}
    seen = np.zeros(len(scene.centers), bool)
    for name, direction in _VIEWS.items():
        save(name, _draw(scene, direction, seen=seen, silhouettes=masks if name in ("front", "right") else None))
    save("silhouette", _silhouette(masks))
    for mode in ("exploded", "transparent", "section"):
        save(mode, _draw(scene, _VIEWS["front"] if mode == "section" else _ISO, mode))
    low, high = scene.triangles.min((0, 1)), scene.triangles.max((0, 1))
    dimensions = high - low
    span = dimensions.max()
    hidden = [i for i in scene.pieces if not seen[i]]
    form = dict(mesh_span_mm={key: round(float(value), 4)
                             for key, value in zip(("width", "depth", "height"), dimensions)},
                silhouette="silhouette.png shows front on the left and right side on the right at the same scale.",
                occluded=[scene.pieces[i] for i in hidden])
    if hidden:
        i = hidden[0]
        center = (low + high) / 2
        center[0] = scene.centers[i, 0]
        save("section-detail", _draw(scene, _VIEWS["right"], "section", detail=(center, max(dimensions[1:]) * 1.11)))
        form["section_detail"] = dict(view="section-detail.png", piece=scene.pieces[i], x_mm=round(float(center[0]), 4))
    selected = []
    for center, width in scene.details:
        width = max(width, span * 0.22)
        if width > span or any(np.linalg.norm(center - c) < width / 3 for c in selected):
            continue
        selected.append(center)
        save(f"detail-{len(selected)}", _draw(scene, _ISO, detail=(center, width)))
        if len(selected) >= 3:
            break
    return files, form
