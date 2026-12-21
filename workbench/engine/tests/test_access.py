from types import SimpleNamespace

from build123d import Box, Cylinder, Pos, Rot

from tcad import hardware
from tcad.access import check_insertion, insertion_issue, installed_conflicts
from tcad.schema import Requirement
from tcad.pipeline import Built, Fastener, Joint


def test_access_checks_the_entire_axial_sweep_in_the_fastener_frame():
    base = Built(SimpleNamespace(spec=SimpleNamespace(id="base")), world=Pos(10, 25, 2) * Rot(0, 90, 0))
    base.part = (Box(20, 20, 4) - Cylinder(2.5, 6)).moved(Pos(0, 0, -2))
    screw = Fastener("screw", "M4x16", "joint", hardware.screw("M4", 16), Pos(0, 0, 0), 1)
    base.hardware.append(screw)
    guard = Built(SimpleNamespace(spec=SimpleNamespace(id="guard")), world=base.world * Pos(0, 0, 18))
    built = {"base": base, "guard": guard}
    guard.part = Box(20, 20, 2) - Cylinder(3, 4)
    assert not (screw.shape & (Pos(0, 0, 18) * guard.part))
    assert "guard blocks straight insertion" in insertion_issue("joint", built)
    assert insertion_issue("other", built) is None
    guard.part = Box(20, 20, 2) - Cylinder(3.6, 4)
    assert insertion_issue("joint", built) is None
    base.hardware.append(Fastener("washer", "M4", "joint", hardware.washer("M4"), Pos(0, 0, 0), 1))
    assert "M4 washer" in insertion_issue("joint", built)
    base.hardware = [Fastener("nut", "M4", "joint", hardware.nut("M4"), Pos(0, 0, 0), 1)]
    assert "M4 nut" in insertion_issue("joint", built)
    guard.part = Box(20, 20, 2) - Cylinder(4.6, 4)
    assert insertion_issue("joint", built) is None


def test_installed_stacks_must_clear_each_other_across_holes_and_connections():
    frame = Pos(20, 5, 4) * Rot(20, 40, 90)
    a, b = (Built(SimpleNamespace(spec=SimpleNamespace(id=k)), world=frame) for k in ("a", "b"))
    built = {"a": a, "b": b}
    screw = hardware.screw("M4", 12)
    a.hardware = [Fastener("screw", "M4x12", "join", screw, Pos(), 1, 0),
                  Fastener("screw", "M4x12", "join", screw, Pos(5, 0, 0), 1, 1)]
    assert installed_conflicts(built)["join"][0] == "fail"
    # Both M4 heads have radius 3.5 mm. Exact tangency is allowed.
    a.hardware[1].pose = Pos(7, 0, 0)
    assert installed_conflicts(built) == {}
    b.world = frame * Pos(-12, 0, 0)
    b.hardware = [Fastener("screw", "M4x12", "second", screw, Pos(10, 0, 0), 1, 0)]
    assert {k: v[0] for k, v in installed_conflicts(built).items()} == {"join": "fail", "second": "fail"}


def test_rotated_collar_can_defer_only_a_reaching_screw_with_a_clear_head_path():
    from tcad.rotating_parts import make_part
    from tcad.shaft_fit import Seat
    from tcad.shaft_sequence import sequence_checks

    frame = Pos(3, 20, 10) * Rot(35, 20, 45)

    def piece(name, shape, location, catalog=None):
        spec = SimpleNamespace(id=name, children=[], bought=SimpleNamespace(catalog=catalog) if catalog else None)
        return Built(SimpleNamespace(spec=spec), part=shape, world=frame * location)

    shaft = piece("shaft", Cylinder(4, 60), Pos())
    model = make_part("collar", bore=8, outer_diameter=18, length=10, screw_diameter=4)
    collar = piece("collar", model.part, Pos(Z=-5), "collar/d8")
    collar.entities, _ = model.resolve("collar")
    screw = piece("lock", hardware.screw("M4", 6), Pos(X=10) * Rot(Y=90), "screw/m4x6")
    seat = Seat(collar, shaft, "collar", "bore", -5, 5, 8)
    built = {item.id: item for item in (shaft, collar, screw)}

    def check():
        return next(sequence_checks(shaft, [seat], built))

    assert check().status == "pass"
    assert "install lock radially last" in check().detail
    # The screw fits at rest and the shank can pass, but the head cannot.
    guard = Box(12, 12, 2) - Cylinder(3, 4)
    built["guard"] = piece("guard", guard, Pos(X=22) * Rot(Y=90))
    blocked = check()
    assert blocked.status == "fail" and "guard blocks" in blocked.detail
    del built["guard"]
    screw.world = frame * Pos(X=11) * Rot(Y=90)
    assert check().status == "fail"


def test_module_entry_checks_the_whole_path_and_restored_cover():
    def piece(name, shape):
        return Built(SimpleNamespace(spec=SimpleNamespace(id=name)), part=shape)

    outer = Box(56, 36, 17).moved(Pos(0, 0, 8.5))
    sealed = outer - Box(52, 32, 13).moved(Pos(0, 0, 8.5))
    base = piece("base", sealed)
    lid = piece("lid", Box(56, 36, 2).moved(Pos(0, 0, 18)))
    built = {"base": base, "lid": lid}
    req = Requirement(id="insert", statement="Seat the module", metric="insertion_overlap_mm3", max=0,
                      insertion=dict(receiver="base", size_mm=[50, 30, 12], center_mm=[0, 0, 8],
                                     entry="+z", side_clearance_mm=1, headroom_mm=1, removed=["lid"]))

    def check():
        return check_insertion(req, built)

    assert "base blocks insertion" in check()["detail"]
    base.part = outer - Box(52, 32, 16).moved(Pos(0, 0, 10))
    assert check()["status"] == "pass"
    # A tall post on the receiver cannot turn empty air into a payload seat.
    base.hardware = [Fastener("screw", "M4x16", "joint", hardware.screw("M4", 16), Pos(35, 0, 32), 1)]
    req.insertion.center_mm = (0, 0, 26)
    assert "outside the bounds of base" in check()["detail"]
    req.insertion.center_mm = (0, 0, 8)
    base.hardware[0].pose = Pos(0, 0, 32)
    assert "base blocks insertion" in check()["detail"]
    base.hardware.clear()
    lid.world = Pos(0, 0, -2.1)
    assert "lid obstructs the seated envelope" in check()["detail"]
    lid.world = Pos(0, 0, 0)
    built["lip"] = piece("lip", Box(10, 1, 0.1).moved(Pos(0, 16, 42)))
    assert "lip blocks insertion" in check()["detail"]
    req.insertion.entry = "-z"
    assert "base blocks insertion" in check()["detail"]
    req.insertion.center_mm = (500, 0, 8)
    assert check()["status"] == "fail"


def test_hinged_entry_requires_an_open_cavity_and_clear_lid_with_installed_hardware():
    outer = Pos(0, 0, 9) * Box(54, 34, 18)
    base = Built(SimpleNamespace(spec=SimpleNamespace(id="base")),
                 part=outer - Pos(0, 0, 9.5) * Box(50, 30, 15))
    lid = Built(SimpleNamespace(spec=SimpleNamespace(id="lid")), part=Box(54, 34, 2), world=Pos(0, 0, 19))
    built = {"base": base, "lid": lid}
    hinge = Joint("rear", "hinge", "lid", ["lid"], (0, 17, 18), (-1, 0, 0), 0, 105, 0, None, None, None, [])
    req = Requirement(id="insert", statement="Load the open case", metric="insertion_overlap_mm3", max=0,
                      insertion=dict(receiver="base", size_mm=[48, 28, 14], center_mm=[0, 0, 9],
                                     entry="+z", side_clearance_mm=0, headroom_mm=0, open_joint="rear", open_deg=90))

    def check():
        return check_insertion(req, built, [hinge])

    assert check_insertion(req, built)["status"] == "not_checked"
    assert "base blocks insertion" in check()["detail"]  # 1 mm roof over a large enough void
    base.part = outer - Pos(0, 0, 11) * Box(50, 30, 18)
    assert check()["status"] == "pass"
    req.insertion.open_deg = 106
    assert check()["status"] == "not_checked"
    req.insertion.open_deg = 45
    assert "lid blocks insertion" in check()["detail"]
    req.insertion.open_deg = 90
    lid.hardware.append(Fastener("screw", "M4", "rear", Box(1, 1, 5), Pos(0, -16, -3.5), 1))
    assert "lid blocks insertion" in check()["detail"]
    lid.hardware.clear()
    req.insertion.headroom_mm = 2.5
    assert "lid obstructs the seated envelope" in check()["detail"]
