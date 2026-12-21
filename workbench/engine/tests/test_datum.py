from types import SimpleNamespace

import pytest
from build123d import Axis, Box, Cylinder, Pos

from tcad.model import Entity, surface_of
from tcad.pipeline import Built, _check_resting, _contact, _snap
from tcad.schema import Connection


def _gate(diameter=12, **changes):
    def piece(name, shape, tag, index):
        face = shape.faces().sort_by(Axis.Z)[index]
        entity = Entity(f"{name}/face:{tag}", face, surface_of(face), tag=tag)
        return Built(SimpleNamespace(spec=SimpleNamespace(id=name)), part=shape, entities=[entity])

    bore = Cylinder(diameter / 2, 8)
    base = Pos(0, 0, 1.5) * Box(60, 38, 3) - bore
    gate = Pos(-10, 0, 1) * Box(40, 33.4, 2) - Pos(-20, 0, 0) * bore
    built = {"base": piece("base", base, "land", -1), "gate": piece("gate", gate, "under", 0)}
    marks = dict(put_at_mm=(-20, 0, 0), onto_at_mm=(0, 0, 3), offset_mm=(-20, 0, 0))
    connection = Connection(id="travel", put="gate/face:under", onto="base/face:land", **(marks | changes))
    return connection, built


def _place(connection, built):
    gate, free = _contact(connection, 0, built)
    _, fixed = _contact(connection, 1, built)
    gate.world, matched = _snap(fixed, free, 0)
    assert matched
    return _check_resting(connection, built, None, {})


@pytest.mark.parametrize("diameter", [12, 16])
def test_bore_centres_set_the_gate_pose_even_as_the_face_centroid_moves(diameter):
    connection, built = _gate(diameter)
    assert _place(connection, built).status == "pass"
    assert tuple(built["gate"].world.position) == pytest.approx((0, 0, 3))


@pytest.mark.parametrize("field", ["put_at_mm", "onto_at_mm"])
def test_each_reference_must_lie_in_its_own_plane(field):
    connection, built = _gate(**{field: (0, 0, 1)})
    result = _check_resting(connection, built, None, {})
    assert result.status == "fail"
    assert field in result.detail and "off the plane" in result.detail


def test_coincident_reference_points_still_require_real_support():
    connection, built = _gate(offset_mm=(-200, 0, 0))
    result = _place(connection, built)
    assert result.status == "fail"
    assert "No shared contact area" in result.detail
