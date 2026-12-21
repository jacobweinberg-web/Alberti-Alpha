import json
import struct

import pytest

from tcad.geometry.glb import validate


def triangle(**changes) -> bytes:
    binary = struct.pack("<9f", 0, 0, 0, 1, 0, 0, 0, 1, 0)
    doc = {
        "asset": {"version": "2.0"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}}]}],
        "accessors": [{"type": "VEC3", "componentType": 5126, "count": 3, "bufferView": 0,
                       "min": [0, 0, 0], "max": [1, 1, 0]}],
        "bufferViews": [{"buffer": 0, "byteLength": len(binary)}],
        "buffers": [{"byteLength": len(binary)}],
        **changes,
    }
    metadata = json.dumps(doc).encode()
    metadata += b" " * (-len(metadata) % 4)
    header = struct.pack("<4sIII4s", b"glTF", 2, 28 + len(metadata) + len(binary), len(metadata), b"JSON")
    return header + metadata + struct.pack("<I4s", len(binary), b"BIN\0") + binary


def test_generated_assets_require_embedded_mesh_data():
    validate(triangle())
    for data in (
        triangle()[:-4],
        triangle(meshes=[]),
        triangle(buffers=[{"byteLength": 40}]),
        triangle(bufferViews=[{"buffer": 0, "byteLength": 36, "byteStride": 16}]),
        triangle(meshes=[{"primitives": [{"attributes": {"POSITION": -1}}]}]),
    ):
        with pytest.raises(ValueError):
            validate(data)


def test_reject_external_resources_and_engine_identity_without_echoing_provider_data():
    for data in (
        triangle(images=[{"uri": "https://example.org/private.png?key=secret"}]),
        triangle(buffers=[{"byteLength": 36, "uri": "../secret.bin"}]),
        triangle(asset={"version": "2.0", "generator": "tcad-engine"}),
        triangle(asset={"version": "2.0", "extras": {"joints": []}}),
        triangle(nodes=[{"mesh": 0, "extras": {"subsystem": "secret"}}]),
    ):
        with pytest.raises(ValueError) as caught:
            validate(data)
        assert "secret" not in str(caught.value)
