from pathlib import Path

import pytest
from build123d import Box, Cylinder, Pos, Rot

from tcad import hardware
from tcad.inertia import inertia_g_mm2
from tcad.lift import _document
from tcad.pipeline import Built, Fastener, _export
from tcad.schema import load_design


def test_equal_mass_rotors_have_different_inertia_despite_matching_outer_hulls():
    disk = Cylinder(10, 4)
    ring = disk - Cylinder(9, 6)
    for rotor, bore in [(disk, 0), (ring, 9)]:
        tensor = inertia_g_mm2((0, 0, 0), [(rotor, 100)])
        assert tensor is not None
        assert tensor[2][2] == pytest.approx(100 * (10**2 + bore**2) / 2)
        assert tensor[0][0] == pytest.approx(100 * (3 * (10**2 + bore**2) + 4**2) / 12)


def test_glb_combines_rotated_washer_and_plate_about_local_centre(tmp_path: Path):
    tree = load_design(Path(__file__).parents[2] / "examples/plate_bracket")
    item = Built(tree.by_id()["base_plate"], world=Pos(100, -45, 30) * Rot(0, 0, 90), part=Box(10, 10, 10))
    washer = hardware.washer("M3")
    size = hardware.SIZES["M3"]
    t = size.washer_thickness
    pose = Pos(20, 10, 0) * Rot(0, 90, 0) * Pos(0, 0, -t / 2)
    m = washer.volume / 1000 * hardware.STEEL_G_CM3
    item.hardware.append(Fastener("washer", "M3", "joint", washer, pose, m))
    _export(tree, {item.id: item}, tmp_path, [], {})
    nodes = _document((tmp_path / "model.glb").read_bytes())["nodes"]
    extras = next(n["extras"] for n in nodes if n.get("extras", {}).get("subsystem") == item.id)
    tensor = extras["inertia_g_mm2"]
    plate = 2.70
    reduced = m * plate / (m + plate)
    cube = plate * 10**2 / 6
    radial = (size.washer_diameter**2 + size.washer_hole**2) / 4
    axial = m * radial / 2
    transverse = m * (3 * radial + t**2) / 12
    assert tensor[0] == pytest.approx([cube + axial + reduced * 100, -reduced * 200, 0])
    assert tensor[1] == pytest.approx([-reduced * 200, cube + transverse + reduced * 400, 0])
    assert tensor[2] == pytest.approx([0, 0, cube + transverse + reduced * 500])
