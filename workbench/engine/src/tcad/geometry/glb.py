"""Container preflight for self-contained, unverified generated meshes."""

import json
import struct


_ENGINE_FIELDS = {
    "design", "joints", "mounted", "subsystem", "hardware", "making", "mass_g",
    "center_of_mass_mm", "verdict", "engineering_verification",
}


def _object(obj: dict) -> dict:
    # The viewer interprets these extras as engineering data on assets, nodes and primitives.
    extras = obj.get("extras")
    if isinstance(extras, dict) and _ENGINE_FIELDS.intersection(extras):
        raise ValueError
    if "uri" in obj and not obj["uri"].startswith(("data:image/png;base64,", "data:image/jpeg;base64,")):
        raise ValueError
    return obj


def _uint(number: int) -> int:
    if type(number) is not int or number < 0:
        raise ValueError
    return number


def _check(data: bytes) -> None:
    magic, version, size, length, tag = struct.unpack_from("<4sIII4s", data)
    if (magic, version, size, tag) != (b"glTF", 2, len(data), b"JSON") or length % 4:
        raise ValueError
    end = 20 + length
    binary, tag = struct.unpack_from("<I4s", data, end)
    if tag != b"BIN\0" or binary % 4 or end + 8 + binary != size:
        raise ValueError
    doc = json.loads(data[20:end].decode("utf-8"), object_hook=_object)
    asset = doc["asset"]
    if asset["version"] != "2.0" or asset.get("generator") == "tcad-engine":
        raise ValueError

    (buffer,) = doc["buffers"]
    length = _uint(buffer["byteLength"])
    if "uri" in buffer or not 0 <= binary - length <= 3:
        raise ValueError
    views = doc["bufferViews"]
    for view in views:
        start, span = _uint(view.get("byteOffset", 0)), _uint(view["byteLength"])
        if _uint(view["buffer"]) != 0 or not span or start + span > length:
            raise ValueError

    if not doc["meshes"]:
        raise ValueError
    for mesh in doc["meshes"]:
        if not mesh["primitives"]:
            raise ValueError
        for primitive in mesh["primitives"]:
            position = doc["accessors"][_uint(primitive["attributes"]["POSITION"])]
            if position["type"] != "VEC3" or position["componentType"] != 5126:
                raise ValueError
            view = views[_uint(position["bufferView"])]
            start = _uint(position.get("byteOffset", 0))
            stride = _uint(view.get("byteStride", 12))
            count = _uint(position["count"])
            if not count or start % 4 or view.get("byteOffset", 0) % 4 or stride % 4 or not 12 <= stride <= 252:
                raise ValueError
            if start + (count - 1) * stride + 12 > view["byteLength"]:
                raise ValueError


def validate(data: bytes) -> None:
    """Require one embedded GLB 2 buffer with readable float positions and no external resources."""
    try:
        _check(data)
    except (struct.error, ValueError, TypeError, AttributeError, LookupError, RecursionError):
        raise ValueError("Expected a self-contained generated GLB 2 mesh without engineering metadata") from None
