import math

import pytest
from build123d import GeomType, Pos, Rot

from tcad.gear_trains import CompoundTrain, PlanetaryTrain
from tcad.schema import load_design


GEOMETRY = dict(module_mm=1, face_mm=4, bore_mm=4, backlash_mm=0.1)


def test_compound_shaft_couples_the_two_stages_and_preserves_both_mesh_phases(tmp_path):
    train = CompoundTrain(driver=18, driven=24, pinion=19, output=28, **GEOMETRY)
    angle = -23.5
    rows = train.layout(angle)
    train.write_design(tmp_path / "train", angle)
    tree = load_design(tmp_path / "train")
    assert tree.spec.gear_train.kind == "compound"
    for node in tree.walk():
        row = rows[node.spec.id]
        x, y, z = row["center_mm"]
        assert node.spec.placement.translate_mm == pytest.approx((x, y, z - 2 if row["teeth"] else z))
    assert rows["driven"]["center_mm"][:2] == rows["pinion"]["center_mm"][:2]
    assert rows["driven"]["angle_deg"] == rows["pinion"]["angle_deg"]
    assert rows["driven"]["speed_ratio"] == rows["pinion"]["speed_ratio"] == -0.75
    assert rows["output"]["speed_ratio"] == pytest.approx(0.75 * 19 / 28)
    for a, b in (("driver", "driven"), ("pinion", "output")):
        left, right = rows[a], rows[b]
        assert math.dist(left["center_mm"], right["center_mm"]) == (left["teeth"] + right["teeth"]) / 2
        # A tooth center on one shaft must face a space on its partner.
        assert (-left["angle_deg"] * left["teeth"] +
                (180 - right["angle_deg"]) * right["teeth"]) % 360 == pytest.approx(180)
    with pytest.raises(FileExistsError):
        train.write_design(tmp_path / "train", 0)


def test_odd_tooth_planets_run_inside_a_toothed_ring_on_a_bored_carrier():
    train = PlanetaryTrain(sun=23, planet=25, planets=3, **GEOMETRY)
    ring = train.ring_gear().part
    assert ring.is_valid and len(ring.solids()) == 1
    assert ring.bounding_box().size.Z == pytest.approx(4, abs=1e-5)
    tip = train.ring / 2 - 1
    tips = [e for e in ring.edges() if e.geom_type == GeomType.CIRCLE and abs(e.radius - tip) < 1e-5]
    assert len(tips) == 2 * train.ring
    angle = 37
    rows = train.layout(angle)
    assert rows["carrier"]["speed_ratio"] == pytest.approx(23 / 96)
    assert rows["ring"]["speed_ratio"] == 0
    carrier = train.part("carrier", angle).part.solids()[0]
    planet = train.part("planet_1", angle).part
    sun = train.part("sun", angle).part
    for i in range(1, 4):
        row = rows[f"planet_{i}"]
        x, y, _ = row["center_mm"]
        assert math.hypot(x, y) == pytest.approx(24)
        assert not carrier.is_inside((x, y, 0))
        assert carrier.is_inside((x + 2.2, y, 0))
        theta = math.degrees(math.atan2(y, x))
        assert (73 * (theta - rows["ring"]["angle_deg"]) -
                25 * (theta - row["angle_deg"])) % 360 == pytest.approx(180)
        assert (23 * (theta - angle) + 25 * (theta + 180 - row["angle_deg"])) % 360 == pytest.approx(180)
        assert row["speed_ratio"] == pytest.approx(-23 / (2 * 25))
        assert row["speed_ratio"] - rows["carrier"]["speed_ratio"] == pytest.approx(-23 * 73 / (96 * 25))
    x, y, _ = rows["planet_1"]["center_mm"]
    for other in (sun, ring):
        overlap = other & (Pos(x, y, 0) * planet)
        assert overlap is None or overlap.volume < 1e-7
    # Half a planet tooth pitch deliberately puts the planet into the ring teeth.
    assert (ring & (Pos(x, y, 0) * Rot(0, 0, 180 / 25) * planet)).volume > 0.1


@pytest.mark.parametrize("changes", [
    {"planets": 5},  # 96 pitches are not divisible by five.
    {"planets": 6},  # Assembly phasing works, but adjacent tip circles overlap.
    {"sun": 80}, {"planet": 17}, {"bore_mm": 21}, {"backlash_mm": 0.3},
])
def test_planetary_refuses_incompatible_geometry(changes):
    with pytest.raises(ValueError):
        PlanetaryTrain(**{**GEOMETRY, "sun": 23, "planet": 25, "planets": 3, **changes})
