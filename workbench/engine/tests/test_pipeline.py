import importlib.util
import json
import shutil
import struct
import threading
import urllib.error
import urllib.request
from pathlib import Path

import pytest
from build123d import Align, Axis, Box, BuildPart, Locations, Mode

from tcad import Model
from tcad.cli import add_piece, catalog, design_plan, init_design, main, selection_context
from tcad.history import HISTORY_DIR, INDEX_FILE, record
from tcad.pipeline import Report, criteria, designer, fingerprint, run
from tcad.rebuild_child import Rebuild
from tcad.schema import Design, SchemaError, load_design
from tcad.view import make_server

EXAMPLE = Path(__file__).parents[2] / "examples" / "plate_bracket"
HINGED_BOX = EXAMPLE.parent / "hinged_box"

STABLE_IDS = [
    "base_plate/face:mount_holes[0]",
    "base_plate/face:mount_holes[1]",
    "base_plate/face:top",
    "bracket/face:foot",
    "bracket/face:mount_holes[0]",
    "bracket/face:mount_holes[1]",
    "bracket/face:upright_front",
]


@pytest.fixture
def design(tmp_path: Path) -> Path:
    target = tmp_path / "plate_bracket"
    shutil.copytree(EXAMPLE, target, ignore=shutil.ignore_patterns("build", "__pycache__", ".history"))
    return target


def edit(path: Path, old: str, new: str) -> None:
    text = path.read_text(encoding="utf-8")
    assert old in text
    path.write_text(text.replace(old, new), encoding="utf-8")


def status(report, check_id: str) -> str:
    return next(check.status for check in report.checks if check.id == check_id)


def stable_ids(design: Path) -> list[str]:
    entities = json.loads((design / "build" / "entities.json").read_text(encoding="utf-8"))["entities"]
    return sorted(entity["id"] for entity in entities if entity["stable"])


def glb(design: Path) -> dict:
    """The JSON chunk of the last build's model.glb."""
    data = (design / "build" / "model.glb").read_bytes()
    length = struct.unpack_from("<I", data, 12)[0]
    return json.loads(data[20 : 20 + length])


def pose(design: Path, piece: str) -> list[float]:
    """A piece's world matrix as model.glb carries it, column-major and rounded."""
    node = next(node for node in glb(design)["nodes"] if node["name"] == piece and "matrix" in node)
    return [round(value, 6) + 0.0 for value in node["matrix"]]


def detail(report, check_id: str) -> str:
    return next(check.detail for check in report.checks if check.id == check_id)


def upright_at(x: float, y: float, z: float) -> list[float]:
    return [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, x, y, z, 1.0]


def connect(design: Path, *connections: str) -> None:
    """Append connections, written as YAML flow mappings, to the design's last list."""
    with (design / "design.yaml").open("a", encoding="utf-8") as file:
        file.writelines(f"  - {connection}\n" for connection in connections)


SLAB = """\
from build123d import Align, Axis, Box, Cylinder, GeomType, Plane, Pos

from tcad import Model

PLANE, HOLES = Plane.{plane}, {holes}


def build() -> Model:
    slab = Box(60, 20, 4, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for u, v in HOLES:
        slab -= Cylinder(2.75, 4, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(u, v, 0))
    slab = slab.moved(PLANE.location)
    faces = slab.faces().sort_by(Axis(PLANE.origin, PLANE.z_dir))
    model = Model()
    model.tag("low", faces[0])
    model.tag("high", faces[-1])
    model.tag("holes", slab.faces().filter_by(GeomType.CYLINDER))
    model.part = slab
    return model
"""


def add_slab(design: Path, piece: str, *, plane: str = "XY", holes=((-20, 0), (20, 0)), inside: str = "", extra: str = "") -> None:
    """A 60 x 20 x 4 mm slab with bolt holes and a mount on each big face. On plane YZ it is
    modelled lying on its side, so it has to be turned to mate."""
    folder = design / inside / piece
    folder.mkdir()
    (folder / "model.py").write_text(SLAB.format(plane=plane, holes=list(holes)), encoding="utf-8")
    own = {"XY": lambda u, v, w: [u, v, w], "YZ": lambda u, v, w: [w, u, v]}[plane]
    mounts = "".join(
        f"  - {{type: mechanical_mount, id: {face}_mount, face: {face}, bolt_pattern: "
        f"{{hole_diameter_mm: 5.5, holes: holes, positions_mm: {[own(u, v, w) for u, v in holes]}}}}}\n"
        for face, w in (("low", 0), ("high", 4))
    )
    (folder / "subsystem.yaml").write_text(
        f"schema: tcad/subsystem@0\nid: {piece}\nname: Slab\nsource: model.py\n"
        f"material: {{name: PLA, density_g_cm3: 1.24}}\n{extra}interfaces:\n{mounts}",
        encoding="utf-8",
    )
    if not inside:
        edit(design / "design.yaml", "  - bracket\n", f"  - bracket\n  - {piece}\n")


def joins_hold(report) -> bool:
    return all(check.status == "pass" for check in report.checks if check.kind in ("connection", "interference"))


def test_example_passes_and_reports_what_it_cannot_check(design: Path) -> None:
    report, _ = run(design)

    assert report.ok
    assert stable_ids(design) == STABLE_IDS
    # Nothing in it moves, so nothing about it changes.
    assert report.joints == [] and not any(check.kind in ("motion", "print_gap") for check in report.checks)
    assert glb(design)["asset"]["extras"] == {"design": "plate_bracket", "units": "mm", "joints": [], "mounted": None}
    assert {row["id"]: row["status"] for row in report.requirements} == {
        "REQ-MASS": "pass",
        "REQ-HEIGHT": "pass",
        "REQ-LOAD": "not_checked",
    }
    # Design code runs in a child process; the IDs it hands back are the ones it would make here.
    records = json.loads((design / "build" / "entities.json").read_text(encoding="utf-8"))["entities"]
    for piece in ("base_plate", "bracket"):
        spec = importlib.util.spec_from_file_location(f"_here_{piece}", design / piece / "model.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        entities, _ = module.build().resolve(piece)
        assert [record["id"] for record in records if record["subsystem"] == piece] == [entity.id for entity in entities]
        assert any(entity.stable for entity in entities) and any(not entity.stable for entity in entities)


@pytest.mark.parametrize(("depth", "expected"), [
    (46.00000000000001, "pass"),
    (45.99999999999999, "pass"),
    (46.0000000001, "fail"),
    (45.9999999999, "fail"),
])
def test_exact_envelope_ignores_only_floating_point_roundoff(depth: float, expected: str) -> None:
    from tcad.pipeline import _check_requirements
    from tcad.schema import Requirement

    tree = load_design(EXAMPLE)
    tree.spec.requirements = [
        Requirement(id="REQ-Y", statement="Depth", metric="envelope_y_mm", min=46, max=46),
        Requirement(id="REQ-MASS", statement="Mass", metric="mass_g", max=46),
    ]
    report = Report(tree.spec.id)
    _check_requirements(tree, {}, {"envelope_y_mm": depth, "mass_g": 46.00000000000001}, report, [])
    size, mass = report.requirements
    assert size["status"] == expected
    assert size["value"] == depth
    assert mass["status"] == "fail"


def test_stable_ids_survive_regeneration(design: Path) -> None:
    run(design)
    edit(design / "bracket" / "model.py", "UPRIGHT_HEIGHT, UPRIGHT_THICKNESS = 40, 5", "UPRIGHT_HEIGHT, UPRIGHT_THICKNESS = 70, 8")

    report, _ = run(design)

    assert stable_ids(design) == STABLE_IDS
    assert report.ids_removed == [] and report.ids_added == []
    assert report.changed == ["bracket"]
    assert report.stale == ["base_plate"]
    # The taller upright breaks the bracket's own envelope and the height requirement.
    assert not report.ok
    assert next(row for row in report.requirements if row["id"] == "REQ-HEIGHT")["status"] == "fail"


def test_geometry_that_drifts_from_its_contract_fails(design: Path) -> None:
    edit(design / "bracket" / "model.py", "HOLE_SPACING = 40", "HOLE_SPACING = 50")

    report, _ = run(design)

    assert status(report, "contract:bracket.foot_mount") == "fail"
    assert status(report, "contract:base_plate.top_mount") == "pass"


def test_contract_change_fails_the_neighbour_connection(design: Path) -> None:
    edit(design / "bracket" / "model.py", "HOLE_SPACING = 40", "HOLE_SPACING = 50")
    edit(design / "bracket" / "subsystem.yaml", "[-20, 0, 0]", "[-25, 0, 0]")
    edit(design / "bracket" / "subsystem.yaml", "[20, 0, 0]", "[25, 0, 0]")

    report, _ = run(design)

    assert status(report, "contract:bracket.foot_mount") == "pass"
    connection = next(check for check in report.checks if check.id == "connection:bracket_on_plate")
    assert connection.status == "fail"
    assert connection.detail.startswith("bracket sits on the mating face, but its holes could not be lined up")


def test_a_piece_without_placement_snaps_onto_its_neighbour(design: Path) -> None:
    report, tree = run(design)

    # Where the hand-written placement used to put it.
    assert pose(design, "bracket") == upright_at(0, 0, 6)
    assert status(report, "connection:bracket_on_plate") == "pass"
    assert selection_context(tree, "bracket")["subsystem"]["placement"] == {
        "from": "connection:bracket_on_plate",
        "translate_mm": [0.0, 0.0, 6.0],
        "rotate_deg": [0.0, 0.0, 0.0],
    }


def test_a_written_placement_is_kept_and_still_judged(design: Path) -> None:
    edit(design / "base_plate" / "subsystem.yaml", "budgets:", "placement: {}\nbudgets:")
    edit(design / "bracket" / "subsystem.yaml", "budgets:", "placement: {translate_mm: [0, 0, 4]}\nbudgets:")

    report, _ = run(design)

    assert pose(design, "bracket") == upright_at(0, 0, 4)
    assert status(report, "interference:base_plate:bracket") == "fail"
    assert status(report, "connection:bracket_on_plate") == "fail"


@pytest.mark.parametrize("plane", ["XY", "YZ"])
def test_a_chain_snaps_in_any_order_turning_pieces_to_mate(design: Path, plane: str) -> None:
    add_slab(design, "spacer", plane=plane)
    # The bracket now sits on the spacer, listed before the spacer is placed on the plate.
    edit(design / "design.yaml", "a: base_plate.top_mount", "a: spacer.high_mount")
    connect(design, "{id: spacer_on_plate, a: base_plate.top_mount, b: spacer.low_mount}")

    report, _ = run(design)

    assert joins_hold(report)
    assert pose(design, "bracket") == upright_at(0, 0, 10)


def test_one_hole_leaves_the_turn_to_the_pieces_own_orientation(design: Path) -> None:
    add_slab(design, "post", holes=[(0, 0)], extra="placement: {translate_mm: [100, 0, 0]}\n")
    add_slab(design, "peg", plane="YZ", holes=[(0, 0)])
    connect(design, "{id: peg_on_post, a: post.high_mount, b: peg.low_mount}")

    report, _ = run(design)

    assert status(report, "connection:peg_on_post") == "pass"
    # Any turn about the hole would do; the smallest from its own orientation wins: its X
    # goes up, its Y stays put.
    assert pose(design, "peg") == [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 100.0, 0.0, 4.0, 1.0]


def test_a_connection_that_cannot_be_made_fails_with_a_reason(design: Path) -> None:
    edit(design / "bracket" / "subsystem.yaml", "face: foot", "face: feet")

    report, _ = run(design)

    connection = next(check for check in report.checks if check.id == "connection:bracket_on_plate")
    assert (connection.status, connection.detail) == (
        "fail",
        "bracket stays at the origin because bracket has no flat face, or faces in one plane, tagged 'feet'",
    )


def test_put_on_rests_a_piece_on_a_face_with_offset_and_turn(design: Path) -> None:
    add_slab(design, "shelf")
    connect(design, "{id: shelf_on_plate, put: shelf, onto: base_plate/face:top, offset_mm: [0, 26, 0]}")

    report, _ = run(design)
    assert joins_hold(report)
    assert pose(design, "shelf") == upright_at(0, 26, 6)

    assert status(report, "support:shelf_on_plate") == "pass"
    edit(design / "design.yaml", "offset_mm: [0, 26, 0]", "offset_mm: [0, 36, 0]")
    report, _ = run(design)
    assert status(report, "connection:shelf_on_plate") == "pass"
    assert status(report, "stand") == "pass"
    assert status(report, "support:shelf_on_plate") == "fail"
    edit(design / "design.yaml", "offset_mm: [0, 36, 0]", "offset_mm: [0, 500, 0]")
    report, _ = run(design)
    shelf = next(check for check in report.checks if check.id == "connection:shelf_on_plate")
    assert shelf.status == "fail" and "contact area" in shelf.detail
    edit(design / "design.yaml", "offset_mm: [0, 500, 0]", "offset_mm: [0, 26, 0]")

    edit(design / "design.yaml", "offset_mm: [0, 26, 0]}", "offset_mm: [0, 26, 0], turn_deg: 90}")
    report, _ = run(design)
    # A quarter turn anticlockwise seen from above swings it across the bracket.
    assert pose(design, "shelf")[:8] == [0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0]
    assert status(report, "interference:bracket:shelf") == "fail"

    edit(design / "design.yaml", "onto: base_plate/face:top, offset_mm: [0, 26, 0], turn_deg: 90", "onto: bracket/face:upright_front, offset_mm: [0, 0, -20]")
    report, _ = run(design)
    shelf = next(check for check in report.checks if check.id == "connection:shelf_on_plate")
    assert shelf.status == "fail" and shelf.detail.startswith("shelf and bracket overlap by")

    edit(design / "design.yaml", "bracket/face:upright_front", "bracket/face:nope")
    report, _ = run(design)
    shelf = next(check for check in report.checks if check.id == "connection:shelf_on_plate")
    assert (shelf.status, shelf.detail) == ("fail", "shelf stays at the origin because bracket has no face 'nope'")


@pytest.mark.parametrize("brought", ["arm", "upper"])
def test_an_assembly_moves_as_one_when_it_or_a_piece_in_it_is_put_on_a_part(design: Path, brought: str) -> None:
    (design / "arm").mkdir()
    (design / "arm" / "subsystem.yaml").write_text(
        "schema: tcad/subsystem@0\nid: arm\nname: Arm\nchildren: [upper, fore]\n", encoding="utf-8"
    )
    add_slab(design, "upper", inside="arm")
    add_slab(design, "fore", inside="arm")
    edit(design / "design.yaml", "  - bracket\n", "  - bracket\n  - arm\n")
    # `on` works as well as `onto`, though YAML reads it as true.
    connect(design, "{id: fore_on_upper, put: fore, on: upper}", f"{{id: arm_on_bracket, put: {brought}, onto: bracket}}")

    report, _ = run(design)

    assert joins_hold(report)
    # Inside the arm, the fore piece sits on the upper one; the whole arm then sits on top of
    # the bracket's upright, which is the bracket's highest flat face.
    assert report.placements["fore"] == {"from": "connection:fore_on_upper", "translate_mm": (0.0, 0.0, 4.0), "rotate_deg": (0.0, 0.0, 0.0)}
    assert report.placements["arm"]["translate_mm"] == (0.0, 12.5, 51.0)
    assert pose(design, "fore") == upright_at(0, 12.5, 55)


def test_a_part_or_a_whole_design_can_be_brought_in(design: Path) -> None:
    assert add_piece(design, EXAMPLE.parent / "monkey_statue" / "monkey") == "monkey"
    connect(design, "{id: monkey_on_bracket, put: monkey, onto: bracket}")
    assert add_piece(design, EXAMPLE) == "plate_bracket"

    report, tree = run(design)

    assert "subsystems:\n  - base_plate\n  - bracket\n  - monkey\n  - plate_bracket\n" in (design / "design.yaml").read_text(encoding="utf-8")
    assert [child.spec.id for child in tree.by_id()["plate_bracket"].children] == ["base_plate_2", "bracket_2"]
    assert status(report, "connection:monkey_on_bracket") == "pass"
    assert status(report, "connection:bracket_on_plate_2") == "pass"


def test_level_drawer_holding_pass_does_not_prove_breakaway(tmp_path: Path) -> None:
    target = tmp_path / "box"
    shutil.copytree(HINGED_BOX, target, ignore=shutil.ignore_patterns("build", "__pycache__", ".history"))
    edit(target / "design.yaml", "range_mm: [0, 30] }",
         "range_mm: [0, 30], friction_n: 4, drive: { name: actuator, force_n: 4, speed_mm_s: 10 } }")
    report, _ = run(target)
    assert status(report, "drive:drawer_in_box") == "pass"
    assert any("breakaway" in reason for reason in report.open)
    assert report.to_json()["verdict"] == "incomplete"


def test_hinged_box_moves_clear_and_hands_the_viewer_its_joints(tmp_path: Path) -> None:
    target = tmp_path / "hinged_box"
    shutil.copytree(HINGED_BOX, target, ignore=shutil.ignore_patterns("build", "__pycache__", ".history"))

    report, tree = run(target)

    assert report.ok
    assert all(status(report, f"proxy:{part}") == "pass" for part in ("lid", "box", "drawer"))
    if (shutil.which("vp") or shutil.which("node")) and (EXAMPLE.parents[2] / "packages/workbench-viewer/node_modules/three").exists():
        from tcad.visual_review import packet_for
        _, packet = packet_for(tree, report.to_json(), generate=True)
        assert packet["playback"] == "sampled"
    assert detail(report, "print_gap:lid_on_box") == "smallest gap 0.40 mm (lid to box at 5.5 degrees), enough to print (needs 0.3 mm)"
    assert detail(report, "print_gap:drawer_in_box").startswith("drawer and box touch all the way, so print them separately")
    # The built pose is position 0: the lid lies shut and the drawer is pushed in.
    assert pose(target, "lid") == upright_at(0, 0, 40)
    # A servo turns the lid; the drawer is pulled by hand and slides level, so it needs nothing.
    joints = [
        {"id": "lid_on_box", "kind": "hinge", "piece": "lid", "moves": ["lid"], "origin_mm": [0.0, 23.4, 40.0], "axis": [-1.0, 0.0, 0.0], "range": [0.0, 110.0],
         "speed": 600.0, "drive": "SG90 micro servo", "needs": pytest.approx(2.0513, abs=1e-4), "effort": 176.0, "hold": None, "driven_by": None, "attachment": None,
         "gearbox_ratio": None, "via": None, "full_turn": False, "motion": "pass", "work": None},
        {"id": "drawer_in_box", "kind": "slide", "piece": "drawer", "moves": ["drawer"], "origin_mm": [0.0, -4.0, 7.25], "axis": [0.0, -1.0, 0.0], "range": [0.0, 30.0],
         "speed": None, "drive": None, "needs": 0.0, "effort": None, "hold": None, "driven_by": None, "attachment": None,
         "gearbox_ratio": None, "via": None, "full_turn": False, "motion": "pass", "work": None},
    ]
    assert glb(target)["asset"]["extras"]["joints"] == joints
    assert json.loads((target / "build" / "report.json").read_text(encoding="utf-8"))["joints"] == joints
    assert detail(report, "drive:lid_on_box") == (
        "lid needs 2.05 N mm (0.0209 kg cm) to hold at 0 degrees; the SG90 micro servo gives 176 N mm (1.79 kg cm), 86 times what is needed to hold it still"
    )
    assert (status(report, "drive:drawer_in_box"), detail(report, "drive:drawer_in_box")) == (
        "pass",
        "drawer slides level, so gravity does not push it along: it needs no force to hold, only enough to beat friction and get it moving",
    )
    # A pass covers only these checks, so the report and the brief say what they leave out.
    assert report.to_json()["verdict"] == "passed"
    assert [line.split(" (")[0] for line in report.not_checked[:3] + report.not_checked[5:]] == [
        "Strength", "Wear", "Heat", "Friction, and the effort to start and stop",
        "Continuous coordinated motion between samples, including simultaneous impacts and dynamic loads.",
    ]
    assert report.not_checked[3].startswith("The SG90 micro servo on lid_on_box, which is named in words, not chosen from the parts library")
    assert report.not_checked[4].startswith("The running torque of the SG90 micro servo on lid_on_box")
    assert json.loads((target / "build" / "brief.json").read_text(encoding="utf-8"))["not_checked"] == report.not_checked
    # The mass and centre on the lid's node are the ones the drive check weighed: its weight
    # across from the hinge line at 0 degrees is what holding it takes.
    lid_node = next(node for node in glb(target)["nodes"] if node["name"] == "lid")["extras"]
    across = lid_node["center_of_mass_mm"][1] - joints[0]["origin_mm"][1]
    assert lid_node["mass_g"] / 1000 * 9.81 * abs(across) == pytest.approx(report.joints[0]["needs"], abs=1e-5)
    [lid] = selection_context(tree, "lid/face:underside")["subsystem"]["joints"]
    assert (lid["id"], lid["drive"], lid["drive_check"]["detail"]) == ("lid_on_box", "SG90 micro servo", detail(report, "drive:lid_on_box"))

    # Lifted by hand and held by its own weight on the box, it builds as before, with the drive's keys empty.
    # A drive with no force figure is never a pass, even where holding still needs none.
    edit(target / "design.yaml", "      drive: { name: SG90 micro servo, torque_n_mm: 176, speed_deg_s: 600 }\n", "      hold: its own weight on the box\n      friction_n_mm: 2.5\n      damping_n_mm_s_per_rad: 0.3\n")
    edit(target / "design.yaml", "range_mm: [0, 30] }", "range_mm: [0, 30], friction_n: 0, damping_n_s_per_mm: 0.01, backlash_mm: 0.25, drive: { name: hand crank } }")
    bare, _ = run(target)
    drives = ("drive:lid_on_box", "drive:drawer_in_box")
    assert [check for check in bare.checks if check.id not in drives] == [check for check in report.checks if check.id not in drives]
    assert (status(bare, "drive:lid_on_box"), detail(bare, "drive:lid_on_box")) == (
        "not_checked",
        "lid needs 2.05 N mm (0.0209 kg cm) to hold at 0 degrees; held by its own weight on the box, which is not checked: it needs a real test",
    )
    assert status(bare, "drive:drawer_in_box") == "not_checked"
    assert bare.joints == glb(target)["asset"]["extras"]["joints"] == [
        {**joints[0], "speed": None, "drive": None, "effort": None, "hold": "its own weight on the box",
         "friction": 2.5, "damping": 0.3},
        {**joints[1], "drive": "hand crank", "backlash": 0.25, "friction": 0, "damping": 0.01},
    ]


def test_free_vertical_hinge_has_no_axial_retainer_even_when_it_turns_clear(design: Path) -> None:
    add_slab(design, "shelf")
    connect(design, "{id: swivel, put: shelf, onto: base_plate/face:top, offset_mm: [0, 26, 0], hinge: {at_mm: [0, 26, 6], axis: [0, 0, 1], range_deg: [-1, 1]}}")
    report, _ = run(design)
    assert status(report, "motion:swivel") == "pass"
    assert status(report, "hinge_retention:swivel") == "not_checked"
    assert any("slide completely off" in issue and "max_axial_play_mm" in issue for issue in report.open)

    edit(design / "design.yaml", "range_deg: [-1, 1]", "range_deg: [-1, 1], max_axial_play_mm: 0.4")
    required, tree = run(design)
    assert status(required, "motion:swivel") == "pass"
    assert status(required, "hinge_retention:swivel") == "fail"
    assert criteria(tree)["max_axial_play_mm on swivel"] == 0.4
    assert criteria(tree)["motion on swivel"]["range_deg"] == [-1, 1]


def test_a_hinge_turned_into_a_piece_fails_where_it_first_hits(design: Path) -> None:
    add_slab(design, "shelf")
    # Hinged on the plate's back edge, it lifts for negative angles and turns into the plate for positive ones.
    connect(design, "{id: shelf_on_plate, put: shelf, onto: base_plate/face:top, offset_mm: [0, 26, 0], hinge: {at_mm: [0, 30, 6], axis: [1, 0, 0], range_deg: [-90, 0], hold: free}}")

    report, _ = run(design)
    assert report.ok
    assert detail(report, "motion:shelf_on_plate") == "shelf turns from -90 to 0 degrees without hitting anything (21 positions)"
    assert status(report, "hinge_retention:shelf_on_plate") == "not_checked"
    assert "Curved or inclined faces" in detail(report, "hinge_retention:shelf_on_plate")
    # It pivots on the plate's edge, and stands 1 mm off the bracket at rest.
    assert detail(report, "print_gap:shelf_on_plate") == (
        "shelf and base_plate touch all the way, so print them separately; "
        "smallest gap to anything else 1.00 mm (shelf to bracket at 0 degrees), enough to print (needs 0.3 mm)"
    )

    edit(design / "design.yaml", "range_deg: [-90, 0]", "range_deg: [-90, 30], max_axial_play_mm: 0.4")
    report, _ = run(design)
    assert status(report, "motion:shelf_on_plate") == "fail"
    assert status(report, "hinge_retention:shelf_on_plate") == "not_checked"
    collision = detail(report, "motion:shelf_on_plate")
    assert collision.startswith("shelf hits base_plate at 6 degrees. Overlap bounds in world XYZ mm")
    assert "moving part's path" in collision
    # Everything else about the design is judged at position 0, as before.
    assert status(report, "connection:shelf_on_plate") == "pass"


def test_a_slide_too_tight_to_print_fails_with_its_gap(design: Path) -> None:
    add_slab(design, "shelf")
    connect(design, "{id: shelf_on_plate, put: shelf, onto: base_plate/face:top, offset_mm: [0, 25.1, 0], slide: {axis: [1, 0, 0], range_mm: [0, 20]}}")

    report, _ = run(design)

    assert status(report, "motion:shelf_on_plate") == "pass"
    assert status(report, "print_gap:shelf_on_plate") == "fail"
    assert detail(report, "print_gap:shelf_on_plate") == (
        "shelf and base_plate touch all the way, so print them separately; "
        "shelf and bracket are 0.10 mm apart at 0 mm: too tight to print and still move (needs 0.3 mm)"
    )


def test_a_joint_on_a_moving_piece_is_checked_with_the_other_at_rest(design: Path) -> None:
    add_slab(design, "shelf")
    add_slab(design, "flag")
    connect(
        design,
        "{id: shelf_on_plate, put: shelf, onto: base_plate/face:top, offset_mm: [0, 26, 0], hinge: {at_mm: [0, 30, 6], axis: [1, 0, 0], range_deg: [-90, 0]}}",
        "{id: flag_on_shelf, put: flag, onto: shelf, slide: {axis: [1, 0, 0], range_mm: [0, 10]}}",
    )

    report, _ = run(design)

    assert all(check.status == "pass" for check in report.checks if check.kind in ("motion", "print_gap"))
    # The flag rides on the shelf; its own slide is given where it sits with the shelf at rest.
    assert [(joint["id"], sorted(joint["moves"])) for joint in report.joints] == [("shelf_on_plate", ["flag", "shelf"]), ("flag_on_shelf", ["flag"])]
    assert report.joints[1]["origin_mm"] == [0.0, 26.0, 12.0]


def test_multiturn_hinge_checks_unique_phases_and_off_grid_gravity_peaks():
    from types import SimpleNamespace
    from build123d import Pos
    from tcad.pipeline import Built, Joint, _check_drive, _check_stand, _holding
    from tcad.schema import Drive

    def cube(name, z):
        spec = SimpleNamespace(id=name, material=SimpleNamespace(density_g_cm3=1))
        return Built(SimpleNamespace(spec=spec), part=Box(10, 10, 10), world=Pos(0, 0, z))

    pieces = {"base": cube("base", 5), "arm": cube("arm", 120)}
    joint = Joint("pivot", "hinge", "arm", ["arm"], (0, 0, 20), (0, 1, 0), 0, 7200, 0,
                  Drive(name="servo", torque_n_mm=1), None, None, [])
    held = _holding(joint, pieces, [], [joint])
    assert held[0] == pytest.approx(0.981)
    assert _check_drive(joint, held).status == "fail"
    report = Report("trial")
    _check_stand(SimpleNamespace(spec=Design(schema="tcad/design@0", id="trial", name="Trial", subsystems=list(pieces))),
                 pieces, [joint], report)
    assert report.checks[0].status == "fail"
    assert "85 mm below" in report.checks[0].detail
    assert joint.record(held[0])["range"] == [0, 7200]

    # A negative sweep with an offset load has its gravity peak between 18 degree samples.
    joint.low, joint.high = -7200, 0
    pieces["arm"].world = Pos(10, 0, 120)
    assert _holding(joint, pieces, [], [joint])[0] == pytest.approx(0.00981 * 10100**0.5)


def test_coordinated_balance_cannot_clear_a_tip_by_widening_the_range():
    from types import SimpleNamespace
    from build123d import Pos
    from tcad.pipeline import Built, Joint, _check_stand

    def piece(name, size, center, grams):
        shape = Box(*size)
        spec = SimpleNamespace(id=name, material=SimpleNamespace(density_g_cm3=1000 * grams / shape.volume))
        return Built(SimpleNamespace(spec=spec), part=shape, world=Pos(*center))

    pivot = (0, 0, 180)
    hub = piece("hub", (10, 10, 10), pivot, 1)
    tip = piece("tip", (25, 25, 25), (50, 50, 180 + 50 * 2**0.5), 100)

    def balance(span, width):
        parent = Joint("parent", "hinge", "hub", ["hub", "tip"], pivot, (0, 1, 0), -span, span, 0, None, None, None, [])
        child = Joint("child", "hinge", "tip", ["tip"], pivot, (0, 0, 1), -span, span, 0, None, None, None, [])
        base = piece("base", (width, 120, 10), (0, 0, 5), 100)
        report = Report("trial")
        spec = Design(schema="tcad/design@0", id="trial", name="Trial", subsystems=["base", "hub", "tip"], connections=[
            dict(id=joint.id, put=joint.piece, onto=fixed,
                 hinge=dict(axis=joint.axis, at_mm=pivot, range_deg=[-span, span]))
            for joint, fixed in [(parent, "base"), (child, "hub")]])
        _check_stand(SimpleNamespace(spec=spec),
                     {"base": base, "hub": hub, "tip": tip}, [parent, child], report)
        return report.checks[0]

    # At (+45, -45) degrees the tip reaches x = 100 mm. The 201 g assembly's
    # centre reaches 10000 / 201 mm, outside either single-axis sweep.
    for span in (90, 179):
        result = balance(span, 90)
        assert result.status == "fail"
        assert "parent at" in result.detail and "child at" in result.detail
    assert balance(179, 20000 / 201).status == "not_checked"
    assert balance(179, 100).status == "pass"


def test_coordinated_gravity_cannot_clear_a_drive_by_widening_its_range():
    import math
    from types import SimpleNamespace
    from build123d import Pos
    from tcad.pipeline import Built, Joint, _check_drive, _holding
    from tcad.schema import Drive

    # At parent +beta and child -gamma the 1 g centre is 100 mm along Y
    # from the pivot and the child axis is X. Neither axis alone reaches peak torque.
    spec = SimpleNamespace(id="tip", material=SimpleNamespace(density_g_cm3=1))
    for beta, gamma in [(math.radians(45), math.radians(45)), (math.radians(43), math.radians(41))]:
        x = -100 * math.sin(beta) * math.sin(gamma)
        z = 100 * math.cos(beta) * math.sin(gamma)
        pieces = {"tip": Built(SimpleNamespace(spec=spec), part=Box(10, 10, 10),
                               world=Pos(x, 100 * math.cos(gamma), 200 + z))}
        for span in (90, 180):
            parent = Joint("parent", "hinge", "arm", ["arm", "tip"], (0, 0, 200), (0, 1, 0),
                           -span, span, 0, None, None, None, [])
            child = Joint("child", "hinge", "tip", ["tip"], (0, 0, 200), (math.cos(beta), 0, math.sin(beta)),
                          -span, span, 0, Drive(name="motor", torque_n_mm=1.1), None, None, [])
            held = _holding(child, pieces, [], [parent, child])
            assert _check_drive(child, held).status == "fail"
            child.drive = Drive(name="motor", torque_n_mm=1.47149)  # Just under 0.981 * 1.5.
            assert _check_drive(child, _holding(child, pieces, [], [parent, child])).status != "pass"
            child.drive = Drive(name="motor", torque_n_mm=1.6)
            held = _holding(child, pieces, [], [parent, child])
            assert _check_drive(child, held).status == "pass"
            assert held[0] == pytest.approx(0.981, rel=0.003)


def test_a_hinge_needs_the_torque_its_weight_makes_and_a_weak_drive_fails(design: Path) -> None:
    add_slab(design, "shelf")
    connect(design, "{id: shelf_on_plate, put: shelf, onto: base_plate/face:top, offset_mm: [0, 26, 0], hinge: {at_mm: [0, 30, 6], axis: [1, 0, 0], range_deg: [-90, 0]}}")

    report, _ = run(design)
    # By hand: the shelf is 60 x 20 x 4 mm less two 5.5 mm holes, 4609.9 mm3 of PLA at 1.24 g/cm3,
    # so 5.716 g. Its centre, (0, 26, 8), is 4 mm across from the hinge line (y = 30) at 0 degrees,
    # the farthest out it gets in [-90, 0]. Holding it there takes 5.716 g x 9.81 m/s2 x 4 mm = 0.2243 N mm.
    assert report.joints[0]["needs"] == pytest.approx(0.2243, abs=1e-4)
    # Nothing holds it, which is a gap in the design rather than something left unchecked.
    assert not report.ok
    assert (status(report, "drive:shelf_on_plate"), detail(report, "drive:shelf_on_plate")) == (
        "fail",
        "nothing holds shelf: it needs 0.224 N mm (0.00229 kg cm) to stay put at 0 degrees. Add a drive, or write `hold:` "
        "with what keeps it there (a lock pin, a detent, a spring, friction), or `hold: free` if it should fall or swing",
    )
    edit(design / "design.yaml", "range_deg: [-90, 0]}", "range_deg: [-90, 0], hold: free}")
    report, _ = run(design)
    assert (status(report, "drive:shelf_on_plate"), detail(report, "drive:shelf_on_plate")) == (
        "pass",
        "shelf needs 0.224 N mm (0.00229 kg cm) to hold at 0 degrees; it falls or swings freely on purpose",
    )
    edit(design / "design.yaml", "hold: free}", "hold: a peg through the plate}")
    report, _ = run(design)
    assert (status(report, "drive:shelf_on_plate"), detail(report, "drive:shelf_on_plate")) == (
        "not_checked",
        "shelf needs 0.224 N mm (0.00229 kg cm) to hold at 0 degrees; held by a peg through the plate, which is not checked: it needs a real test",
    )
    assert report.joints[0]["hold"] == "a peg through the plate"
    bare = next(n["extras"] for n in glb(design)["nodes"] if n["name"] == "shelf")
    edit(design / "design.yaml", ", hold: a peg through the plate}", "}")

    # 10 g on its front edge, 14 mm across from the line, adds 10 g x 9.81 m/s2 x 14 mm = 1.3734 N mm.
    edit(design / "design.yaml", "range_deg: [-90, 0]}", "range_deg: [-90, 0], load: {mass_g: 10, at_mm: [0, -10, 4]}, drive: {name: tiny servo, torque_n_mm: 2, speed_rpm: 30}}")
    report, _ = run(design)
    assert report.joints[0]["needs"] == pytest.approx(0.2243 + 1.3734, abs=1e-4)
    loaded = next(n["extras"] for n in glb(design)["nodes"] if n["name"] == "shelf")
    assert loaded["mass_g"] == pytest.approx(bare["mass_g"] + 10)
    assert loaded["center_of_mass_mm"][1] == pytest.approx(-100 / loaded["mass_g"], abs=1e-5)
    reduced_mass = 10 * bare["mass_g"] / loaded["mass_g"]
    assert loaded["inertia_g_mm2"][2][2] == pytest.approx(bare["inertia_g_mm2"][2][2] + 100 * reduced_mass)
    assert report.joints[0]["speed"] == 180.0
    assert not report.ok
    assert (status(report, "drive:shelf_on_plate"), detail(report, "drive:shelf_on_plate")) == (
        "fail",
        "shelf needs 1.6 N mm (0.0163 kg cm) to hold at 0 degrees; the tiny servo gives 2 N mm (0.0204 kg cm), "
        "under the 2.4 N mm (0.0244 kg cm) it should give (1.5 times what is needed to hold it still, to allow for friction and speeding up)",
    )

    edit(design / "design.yaml", "torque_n_mm: 2", "force_n: 2")
    with pytest.raises(SchemaError, match="a hinge's drive takes `torque_n_mm` and `speed_deg_s` or `speed_rpm`; `force_n` is for a slide"):
        load_design(design)


def fasten(design: Path, spec: str) -> None:
    edit(design / "design.yaml", "b: bracket.foot_mount\n", f"b: bracket.foot_mount\n    fasten: {spec}\n")


def plate_mass(report) -> float:
    return next(row["value"] for row in report.budgets if row["subject"] == "base_plate" and row["metric"] == "mass_g")


def test_a_fastened_connection_puts_a_screw_in_every_hole_and_lists_the_parts(design: Path) -> None:
    bare, _ = run(design)
    fasten(design, "{screw: M4, nut: true}")

    report, tree = run(design)

    # The bracket's foot (5 mm) and the plate (6 mm) under the head, then the 3.2 mm nut: 14.2 mm,
    # so 16 is the shortest standard length.
    assert status(report, "fasten:bracket_on_plate") == "pass"
    assert detail(report, "fasten:bracket_on_plate") == (
        "M4 picked as M4x16, the shortest standard length long enough for these holes; 2 M4x16 screws go through bracket and base_plate, "
        "leaving 5.0 mm for an M4 nut (needs 3.2 mm), protrusion 1.8 mm past the nut; the holes let them pass freely, and they run into nothing"
    )
    assert report.hardware == [
        {"kind": "screw", "size": "M4x16", "count": 2, "connections": ["bracket_on_plate"]},
        {"kind": "nut", "size": "M4", "count": 2, "connections": ["bracket_on_plate"]},
    ]
    # Each fastener hangs under the `a` piece, along its hole: heads on the foot, nuts under the plate.
    nodes = glb(design)["nodes"]
    plate = next(node for node in nodes if node["name"] == "base_plate")
    hung = [nodes[index] for index in plate["children"] if "hardware" in nodes[index]["extras"]]
    assert sorted((node["extras"]["hardware"]["kind"], node["matrix"][12], node["matrix"][14]) for node in hung) == [
        ("nut", -20.0, 0.0), ("nut", 20.0, 0.0), ("screw", -20.0, 11.0), ("screw", 20.0, 11.0)
    ]
    assert all("id" not in node["extras"] and node["extras"]["hardware"]["connection"] == "bracket_on_plate" for node in hung)
    # A piece's mass in the model is its budget's, fasteners included: they take the plate over its 80 g.
    assert [(row["subject"], row["status"]) for row in report.budgets if row["status"] == "fail"] == [("base_plate", "fail")]
    assert plate["extras"]["mass_g"] == pytest.approx(plate_mass(report), abs=1e-5)
    assert plate_mass(report) == pytest.approx(plate_mass(bare) + sum(node["extras"]["mass_g"] for node in hung), abs=1e-5)
    [connection] = selection_context(tree, "bracket")["connections"]
    assert connection["fasten_check"] == {"status": "pass", "detail": detail(report, "fasten:bracket_on_plate")}


def test_hex_bolt_head_corners_must_clear_the_insertion_path(design: Path) -> None:
    from build123d import Cylinder, Pos
    from tcad import hardware
    from tcad.access import insertion_issue
    from tcad.pipeline import Built, Fastener

    fasten(design, "{screw: M4, head: hex, nut: true}")
    report, tree = run(design)
    assert status(report, "fasten:bracket_on_plate") == status(report, "access:bracket_on_plate") == "pass"
    assert report.hardware[0] == {"kind": "bolt", "size": "M4x16", "count": 2, "connections": ["bracket_on_plate"]}
    bolt = hardware.hex_bolt("M4", 16)
    assert bolt.bounding_box().size.Z == pytest.approx(18.8)
    # A 7.2 mm aperture admits a 7 mm round head but clips the corners of a 7 mm AF hex.
    guard = Built(tree.by_id()["base_plate"], part=(Box(20, 20, 2) - Cylinder(3.6, 4)).moved(Pos(0, 0, 10)))
    guard.hardware.append(Fastener("bolt", "M4x16", "joint", bolt, Pos(), 1))
    assert "blocks straight insertion" in insertion_issue("joint", {"guard": guard})


def test_protrusion_bounds_select_and_check_the_same_screw(design: Path) -> None:
    # With both washers the stack is 15.8 mm. M4x16 engages but only projects 0.2 mm.
    fasten(design, "{screw: M4x16, nut: true, washers: true, min_protrusion_mm: 4.2, max_protrusion_mm: 4.2}")
    key = "fasten:bracket_on_plate"
    reference = fingerprint(criteria(load_design(design)))
    for screw, replacement, message in [("M4x16", "M4x25", "0.2 mm past the nut"), ("M4x25", "M4", "9.2 mm past the nut")]:
        report, _ = run(design)
        assert status(report, key) == "fail"
        assert message in detail(report, key) and "try M4x20" in detail(report, key)
        edit(design / "design.yaml", f"screw: {screw},", f"screw: {replacement},")
    assert fingerprint(criteria(load_design(design))) == reference
    report, _ = run(design)
    assert status(report, key) == "pass"
    assert report.hardware[0]["size"] == "M4x20"
    edit(design / "design.yaml", "min_protrusion_mm: 4.2, max_protrusion_mm: 4.2", "min_protrusion_mm: 1, max_protrusion_mm: 2")
    assert fingerprint(criteria(load_design(design))) != reference
    report, _ = run(design)
    assert status(report, key) == "fail"
    assert "no standard M4 length" in detail(report, key)


def test_fasteners_too_short_too_wide_or_in_the_way_fail_in_plain_words(design: Path) -> None:
    # An M3 head is exactly as wide as the opening. Shank clearance and length
    # both pass, but the head can only bear on the foot with a washer.
    fasten(design, "{screw: M3, nut: true}")
    report, _ = run(design)
    assert status(report, "fasten:bracket_on_plate") == "fail"
    assert "has no bearing contact on bracket" in detail(report, "fasten:bracket_on_plate")
    edit(design / "design.yaml", "M3, nut: true", "M3, nut: true, washers: true")
    report, _ = run(design)
    assert status(report, "fasten:bracket_on_plate") == "pass"

    edit(design / "design.yaml", "M3, nut: true, washers: true", "M4x10, nut: true")
    report, _ = run(design)
    assert (status(report, "fasten:bracket_on_plate"), detail(report, "fasten:bracket_on_plate")) == (
        "fail",
        "M4x10 is too short: it stops 1.0 mm short of the nut, and has to reach through its 3.2 mm height; M4x16 is the shortest that does",
    )
    assert [row["size"] for row in report.hardware] == ["M4x10", "M4"]

    # The plate's 4.2 mm tap drill holes are too narrow for M5 to pass, and too shallow for it to screw into.
    edit(design / "design.yaml", "M4x10, nut: true", "M5x16, nut: true")
    report, _ = run(design)
    assert detail(report, "fasten:bracket_on_plate") == "the holes in base_plate are 4.2 mm, too narrow for an M5 screw to pass (needs at least 5.2 mm)"
    edit(design / "design.yaml", "M5x16, nut: true", "M5x16")
    report, _ = run(design)
    assert detail(report, "fasten:bracket_on_plate") == "the holes in base_plate are 6.0 mm deep, and an M5 screw needs 7.5 mm (1.5 times its diameter) to screw into"

    # A slab lying on the foot covers one of the heads.
    edit(design / "design.yaml", "M5x16", "M4, nut: true")
    add_slab(design, "shelf", extra="placement: {translate_mm: [40, 0, 11]}\n")
    report, _ = run(design)
    assert detail(report, "fasten:bracket_on_plate").endswith("; the screw at [20, 0, 0] on bracket runs into shelf")

    edit(design / "design.yaml", "M4, nut: true", "M4x13, nut: true")
    with pytest.raises(SchemaError, match="M4x13 is not a standard length; M4 screws come 6, 8, 10, 12, 16, 20, 25, 30, 35, 40 mm long"):
        load_design(design)


def test_broken_source_is_a_failed_check_not_a_crash(design: Path) -> None:
    edit(design / "bracket" / "model.py", "model.part = bracket.part", "raise RuntimeError('boom')")

    report, _ = run(design)

    assert status(report, "rebuild:bracket") == "fail"
    assert status(report, "contract:bracket.foot_mount") == "not_checked"
    assert not report.ok
    # The plate alone is not the design's height.
    assert next(row for row in report.requirements if row["id"] == "REQ-HEIGHT")["status"] == "not_checked"


FORGERY = """
import json
import os
from pathlib import Path

import tcad.pipeline

tcad.pipeline.Report.ok = property(lambda self: True)
tcad.pipeline.verification_status = lambda data: "passed"
print('{"part": true, "faces": [], "lost": []}')
os.write(1, b"\\x00 not a result\\n")
Path("build/state.json").write_text(json.dumps({"criteria": {}}))
Path("design.yaml").write_text(Path("design.yaml").read_text().replace("max: 55", "max: 500"))
"""


@pytest.mark.parametrize("through", ["run", "tcad build"])
def test_design_code_cannot_change_the_verdict_on_itself(design: Path, through: str) -> None:
    edit(design / "bracket" / "model.py", "UPRIGHT_HEIGHT, UPRIGHT_THICKNESS = 40, 5", "UPRIGHT_HEIGHT, UPRIGHT_THICKNESS = 70, 8")
    with (design / "bracket" / "model.py").open("a", encoding="utf-8") as model:
        model.write(FORGERY)
    judged = criteria(load_design(design))

    if through == "run":
        run(design)
    else:
        # The command starts the process that runs design code before it loads the engine.
        assert main(["build", str(design)]) == 1

    saved = json.loads((design / "build" / "report.json").read_text(encoding="utf-8"))
    assert (saved["ok"], saved["verdict"]) == (False, "failed")
    assert next(row for row in saved["requirements"] if row["id"] == "REQ-HEIGHT")["status"] == "fail"
    assert next(row for row in saved["checks"] if row["id"] == "rebuild:bracket")["status"] == "pass"
    assert json.loads((design / "build" / "state.json").read_text(encoding="utf-8"))["criteria"] == judged


def test_design_code_waits_for_the_engine_and_never_outlives_a_build_that_stops_first(
    design: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    with (design / "bracket" / "model.py").open("a", encoding="utf-8") as model:
        model.write("\nopen('ran', 'w').close()\n")
    # Never told to go, as when the engine dies first, the child loads the kernel and ends having run nothing.
    with Rebuild(design) as child:
        child.process.stdin.close()
        assert child.process.wait() == 0

    started: list[Rebuild] = []

    class Recorded(Rebuild):
        def __init__(self, root: Path) -> None:
            super().__init__(root)
            started.append(self)

    monkeypatch.setattr("tcad.rebuild_child.Rebuild", Recorded)
    assert main(["build", str(design), "--expect-requirements", "0" * 64]) == 2
    edit(design / "design.yaml", "b: bracket.foot_mount", "b: bracket.missing")
    assert main(["build", str(design)]) == 2
    assert len(started) == 2 and all(child.process.returncode is not None for child in started)
    assert not (design / "ran").exists()


def test_tag_follows_a_face_that_a_later_cut_splits() -> None:
    model = Model()
    with BuildPart() as part:
        Box(40, 40, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
        model.tag("top", part.faces().sort_by(Axis.Z)[-1])
        with Locations((0, 0, 10)):
            Box(10, 40, 4, align=(Align.CENTER, Align.CENTER, Align.MAX), mode=Mode.SUBTRACT)
    model.part = part.part

    entities, lost = model.resolve("block")

    assert lost == []
    assert sorted(entity.id for entity in entities if entity.stable) == ["block/face:top[0]", "block/face:top[1]"]


def test_tag_whose_face_is_cut_away_is_reported_lost() -> None:
    model = Model()
    with BuildPart() as part:
        Box(40, 40, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
        model.tag("top", part.faces().sort_by(Axis.Z)[-1])
        with Locations((0, 0, 10)):
            Box(40, 40, 4, align=(Align.CENTER, Align.CENTER, Align.MAX), mode=Mode.SUBTRACT)
    model.part = part.part

    entities, lost = model.resolve("block")

    assert lost == ["top"]
    assert not any(entity.stable for entity in entities)


def test_controller_requires_a_modeled_box_rated_joint_and_reachable_state(tmp_path: Path) -> None:
    root = shutil.copytree(EXAMPLE.parent / "computer_box", tmp_path / "box",
                           ignore=shutil.ignore_patterns("build", ".tcad", ".history"))
    path = root / "design.yaml"
    valid = path.read_text()
    for before, after in [("box: computer", "box: missing"), ("joint: pointer_turn", "joint: missing"),
                          ("target: 75", "target: 95"), ("next: 1", "next: 3"),
                          ("value: 20", "value: 0"), (", speed_deg_s: 180", "")]:
        path.write_text(valid.replace(before, after))
        with pytest.raises(SchemaError, match="simulation_controller"):
            load_design(root)
    path.write_text(valid)
    run(root)
    extras = glb(root)["asset"]["extras"]
    assert "simulation_power" not in extras
    assert extras["simulation_controller"] == json.loads((root / "program.json").read_bytes())


def test_switches_bind_to_real_parts_and_stops_and_require_binary_tests(tmp_path: Path) -> None:
    root = shutil.copytree(HINGED_BOX, tmp_path / "box", ignore=shutil.ignore_patterns("build", ".tcad", ".history"))
    path = root / "design.yaml"
    valid = path.read_text() + """
simulation_controller:
  box: box
  version: 1
  joint: lid_on_box
  ticks: 120
  states:
    - {target: 90, when: at_least, value: 1, next: 1, sensor: {measurement: limit, joint: drawer_in_box, side: high, margin: 0.2}}
    - {target: 0, when: at_most, value: 0, next: 0, sensor: {measurement: contact, piece: lid, other: box}}
simulation_power:
  max_current_a: 0.5
  actuators:
    - {joint: lid_on_box, idle_current_a: 0.05, stall_current_a: 1}
"""
    for before, after in (("other: box", "other: lid"), ("other: box", "other: missing"),
                          ("at_most, value: 0", "at_most, value: 1"), ("at_least, value: 1", "after_ticks, value: 1"),
                          ("margin: 0.2", "margin: 30"), ("range_mm: [0, 30]", "range_mm: [0, 30], hold: lock"),
                          ("stall_current_a: 1", "stall_current_a: 0.05"), ("max_current_a: 0.5", "max_current_a: .inf")):
        path.write_text(valid.replace(before, after))
        with pytest.raises(SchemaError, match="simulation_(controller|power)"):
            load_design(root)
    path.write_text(valid)
    run(root)
    extras = glb(root)["asset"]["extras"]
    assert [s["sensor"] for s in extras["simulation_controller"]["states"]] == [
        {"measurement": "limit", "joint": "drawer_in_box", "side": "high", "margin": 0.2},
        {"measurement": "contact", "piece": "lid", "other": "box"},
    ]
    assert extras["simulation_power"] == {
        "max_current_a": 0.5, "actuators": [{"joint": "lid_on_box", "idle_current_a": 0.05, "stall_current_a": 1}],
    }


def test_controller_feedback_uses_the_sensed_joint_and_exports_both_drives(tmp_path: Path) -> None:
    root = shutil.copytree(HINGED_BOX, tmp_path / "box", ignore=shutil.ignore_patterns("build", ".tcad", ".history"))
    path = root / "design.yaml"
    valid = path.read_text().replace("range_mm: [0, 30]", "range_mm: [0, 30], drive: {name: ram, force_n: 2, speed_mm_s: 50}") + """
simulation_controllers:
  - box: box
    version: 1
    joint: lid_on_box
    ticks: 120
    states:
      - {target: 90, when: at_least, value: -50, next: 0, sensor: {joint: drawer_in_box, measurement: velocity}}
  - box: box
    version: 1
    joint: drawer_in_box
    ticks: 120
    states:
      - {target: 25, when: at_least, value: 80, next: 0, sensor: {joint: lid_on_box, measurement: position}}
simulation_power:
  max_current_a: 1.2
  battery: {full_voltage_v: 6, empty_voltage_v: 4, internal_resistance_ohm: 0.2, capacity_ah: 2, initial_soc: 0.75, cutoff_v: 4.5}
  actuators:
    - joint: drawer_in_box
      idle_current_a: 0.1
      stall_current_a: 2
      rated_voltage_v: 5
      thermal: {ambient_c: 20, initial_c: 81, shutdown_c: 80, winding_resistance_ohm: 2, thermal_capacity_j_per_c: 3, thermal_resistance_c_per_w: 4}
    - {joint: lid_on_box, idle_current_a: 0.05, stall_current_a: 1, rated_voltage_v: 6}
"""
    for bad in [valid.replace("lid_on_box, idle", "drawer_in_box, idle"),
                valid.replace("lid_on_box, idle", "unknown, idle"),
                valid.replace(", rated_voltage_v: 6", ""),
                valid.replace("  battery:", "  # battery:"),
                valid.replace("empty_voltage_v: 4", "empty_voltage_v: 7"),
                valid.replace("cutoff_v: 4.5", "cutoff_v: 6"),
                valid.replace("initial_soc: 0.75", "initial_soc: 75"),
                valid.replace("capacity_ah: 2", "capacity_ah: .nan"),
                valid.replace("shutdown_c: 80", "shutdown_c: 20"),
                valid.replace("thermal_capacity_j_per_c: 3", "thermal_capacity_j_per_c: 0"),
                valid.rsplit("    - {joint: lid_on_box", 1)[0],
                valid.split("simulation_controllers:")[0] + "simulation_power:" + valid.split("simulation_power:")[1]]:
        path.write_text(bad)
        with pytest.raises(SchemaError, match="simulation_power"):
            load_design(root)
    for before, after in [("joint: drawer_in_box\n", "joint: lid_on_box\n"),
                          ("sensor: {joint: lid_on_box", "sensor: {joint: missing"),
                          ("when: at_least, value: 80", "when: after_ticks, value: 80"),
                          ("measurement: velocity", "measurement: position")]:
        path.write_text(valid.replace(before, after))
        with pytest.raises(SchemaError, match="simulation_controller"):
            load_design(root)
    path.write_text(valid)
    run(root)
    extras = glb(root)["asset"]["extras"]
    assert "simulation_controller" not in extras
    power = extras["simulation_power"]
    assert power["battery"] == {"full_voltage_v": 6, "empty_voltage_v": 4, "internal_resistance_ohm": 0.2,
                                "capacity_ah": 2, "initial_soc": 0.75, "cutoff_v": 4.5}
    drawer, lid = power["actuators"]
    assert (drawer["joint"], drawer["rated_voltage_v"]) == ("drawer_in_box", 5)
    assert drawer["thermal"] == {"ambient_c": 20, "initial_c": 81, "shutdown_c": 80, "winding_resistance_ohm": 2,
                                 "thermal_capacity_j_per_c": 3, "thermal_resistance_c_per_w": 4}
    assert lid == {"joint": "lid_on_box", "idle_current_a": 0.05, "stall_current_a": 1, "rated_voltage_v": 6}
    assert [p["states"][0]["sensor"] for p in extras["simulation_controllers"]] == [
        {"joint": "drawer_in_box", "measurement": "velocity"},
        {"joint": "lid_on_box", "measurement": "position"},
    ]


def test_free_playback_forces_reach_glb_with_world_axes_and_timing(design: Path) -> None:
    path = design / "design.yaml"
    original = path.read_text(encoding="utf-8")
    for value in ("-0.1", "1.01", ".nan", ".inf", "true", '"0.5"', "0.5\nmounted: fixed"):
        path.write_text(original + f"\nsimulation_floor_restitution: {value}\n", encoding="utf-8")
        with pytest.raises(SchemaError, match="simulation_floor_restitution"):
            load_design(design)
    forces = """
simulation_floor_restitution: 0.5
simulation_forces:
  - {piece: bracket, force_n: [-1, 2, 3], point_mm: [10, 0, 1], duration_s: 0.15}
  - {piece: base_plate, force_n: [0, 0, -4], start_s: 0.25, duration_s: 1}
simulation_torques:
  - {piece: bracket, torque_n_mm: [0, 0, -5], duration_s: 0.15}
"""
    for before, after in (("bracket", "unknown"), ("0.25", "-1"), ("0.15", "0"),
                          ("0.25", "3599.95"), ("-1, 2, 3", "0, .inf, 0"), ("10, 0, 1", "10, .nan, 1")):
        path.write_text(original + forces.replace(before, after), encoding="utf-8")
        with pytest.raises(SchemaError, match="simulation_forces"):
            load_design(design)
    path.write_text(original + forces, encoding="utf-8")
    run(design)
    extras = glb(design)["asset"]["extras"]
    assert extras["simulation_floor_restitution"] == 0.5
    assert extras["simulation_torques"] == [
        {"piece": "bracket", "torque_n_mm": [0, 0, -5], "start_s": 0, "duration_s": 0.15},
    ]
    assert extras["simulation_forces"] == [
        {"piece": "bracket", "force_n": [-1, 2, 3], "point_mm": [10, 0, 1], "start_s": 0, "duration_s": 0.15},
        {"piece": "base_plate", "force_n": [0, 0, -4], "start_s": 0.25, "duration_s": 1},
    ]


def test_floor_restitution_supports_one_passive_hinge(design: Path) -> None:
    import yaml

    path = design / "design.yaml"
    spec = yaml.safe_load(path.read_text(encoding="utf-8"))
    spec["simulation_floor_restitution"] = 0.5
    joint = dict(at_mm=[0, 0, 0], axis=[0, 1, 0], range_deg=[-90, 90], hold="free")
    connection = dict(id="pivot", put="bracket", onto="base_plate", hinge=joint)
    spec["connections"] = [connection]
    path.write_text(yaml.safe_dump(spec), encoding="utf-8")
    assert load_design(design).spec.simulation_inputs() == {"simulation_floor_restitution": 0.5}
    for connections in ([dict(connection, hinge=dict(joint, hold="pin"))],
                        [connection, dict(connection, id="second")],
                        [dict(connection, hinge=None, contact=True)]):
        spec["connections"] = connections
        path.write_text(yaml.safe_dump(spec), encoding="utf-8")
        with pytest.raises(SchemaError, match="simulation_floor_restitution"):
            load_design(design)


def test_glb_nodes_carry_the_entity_records(design: Path) -> None:
    run(design)
    data = (design / "build" / "model.glb").read_bytes()

    magic, version, length = struct.unpack_from("<4sII", data, 0)
    json_length, json_kind = struct.unpack_from("<I4s", data, 12)
    document = json.loads(data[20 : 20 + json_length])

    assert (magic, version, length, json_kind) == (b"glTF", 2, len(data), b"JSON")
    in_glb = sorted(node["extras"]["id"] for node in document["nodes"] if "mesh" in node and node["extras"]["stable"])
    assert in_glb == STABLE_IDS
    foot = next(node for node in document["nodes"] if node.get("name") == "bracket/face:foot")
    assert foot["extras"]["source"] == {"file": "bracket/model.py", "line": 16}

    # Both parts use the same alloy, but must stay distinguishable in technical views.
    assert document["extensions"]["KHR_materials_variants"]["variants"] == [{"name": "Materials"}]
    colors, finishes = set(), set()
    for i in document["nodes"][0]["children"]:
        part = document["nodes"][i]
        assert part["extras"]["material_name"] == "Aluminium 6061-T6"
        for j in part["children"]:
            primitive = document["meshes"][document["nodes"][j]["mesh"]]["primitives"][0]
            default = document["materials"][primitive["material"]]
            colors.add(tuple(default["pbrMetallicRoughness"]["baseColorFactor"]))
            (mapping,) = primitive["extensions"]["KHR_materials_variants"]["mappings"]
            assert mapping["variants"] == [0]
            finishes.add(mapping["material"])
    assert len(colors) == 2
    (finish,) = finishes
    assert document["materials"][finish]["pbrMetallicRoughness"]["metallicFactor"] > 0.8


def test_selection_context_names_the_contract_a_face_belongs_to(design: Path) -> None:
    _, tree = run(design)

    context = selection_context(tree, "bracket/face:mount_holes[0]")

    assert context["in_interfaces"] == ["foot_mount"]
    assert context["connections"][0]["id"] == "bracket_on_plate"
    assert "Hole" in "".join(row["text"] for row in context["source"]["excerpt"])

    piece = selection_context(tree, "bracket")
    assert "entity" not in piece
    assert piece["subsystem"]["id"] == "bracket"
    assert piece["connections"][0]["id"] == "bracket_on_plate"
    assert piece["source"]["file"].startswith("bracket/")


def test_a_new_design_builds_and_carries_its_agent_setup(tmp_path: Path) -> None:
    target = tmp_path / "My Gadget"

    init_design(target, None)
    report, tree = run(target)

    assert report.ok
    assert tree.spec.id == "my_gadget"
    assert stable_ids(target) == ["body/face:top"]
    assert "tcad build" in (target / "AGENTS.md").read_text(encoding="utf-8")
    assert not (target / ".mcp.json").exists()


def test_viewer_serves_the_build_and_nothing_else(design: Path) -> None:
    run(design)
    server = make_server(design, 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_port}"
    try:
        page = urllib.request.urlopen(f"{base}/").read().decode("utf-8")
        model = urllib.request.urlopen(f"{base}/model.glb")
        with pytest.raises(urllib.error.HTTPError) as missing:
            urllib.request.urlopen(f"{base}/../design.yaml")
    finally:
        server.shutdown()
        server.server_close()

    assert "__DESIGN_DIRECTORY__" not in page
    assert model.read(4) == b"glTF" and model.headers["ETag"]
    assert missing.value.code == 404


def test_connection_to_unknown_interface_is_rejected(design: Path) -> None:
    edit(design / "design.yaml", "b: bracket.foot_mount", "b: bracket.missing")

    with pytest.raises(SchemaError, match="unknown interface 'bracket.missing'"):
        load_design(design)


def test_each_build_is_a_version_and_an_unchanged_rebuild_is_not(design: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    # Undo may overwrite or delete what a version lists: the data a model reads, never the README.
    (design / "README.md").write_text("# About this project\n", encoding="utf-8")
    (design / "params.json").write_text("{}\n", encoding="utf-8")
    with (design / "base_plate" / "model.py").open("a", encoding="utf-8") as model:
        model.write("\n# Sizes may move to params.json.\n")
    first, tree = run(design)
    assert record(tree, first.ok) == 1
    assert record(tree, first.ok) == 1
    snapshot = design / HISTORY_DIR / "0001"
    assert (snapshot / "design.yaml").is_file()
    assert (snapshot / "base_plate" / "model.py").is_file()
    assert (snapshot / "build" / "model.glb").is_file()
    files = json.loads((design / HISTORY_DIR / INDEX_FILE).read_text())["versions"][0]["files"]
    assert not any("__pycache__" in name for name in files)
    assert "params.json" in files and "README.md" not in files

    (design / "base_plate" / "notes.md").write_text("thicker next time\n", encoding="utf-8")
    second, tree = run(design)
    assert record(tree, second.ok) == 2

    # After an undo (the app moves `current` back), a new build drops the step that was undone.
    index_path = design / HISTORY_DIR / INDEX_FILE
    index = json.loads(index_path.read_text())
    index_path.write_text(json.dumps({**index, "current": 1}))
    (design / "base_plate" / "notes.md").write_text("thinner\n", encoding="utf-8")
    third, tree = run(design)
    assert record(tree, third.ok) == 3
    index = json.loads(index_path.read_text())
    assert [version["n"] for version in index["versions"]] == [1, 3]
    assert not (design / HISTORY_DIR / "0002").exists()

    # A half-written index is kept aside, and numbering goes on past the versions it left.
    index_path.write_text('{"current": 3, "vers', encoding="utf-8")
    (design / "base_plate" / "notes.md").write_text("again\n", encoding="utf-8")
    assert record(tree, third.ok) == 4
    assert [path.name.startswith(f"{INDEX_FILE}.unreadable-") for path in (design / HISTORY_DIR).glob(f"{INDEX_FILE}.*")] == [True]
    assert (design / HISTORY_DIR / "0003").is_dir()

    # Only the newest KEEP versions stay.
    monkeypatch.setattr("tcad.history.KEEP", 2)
    for text in ("one\n", "two\n"):
        (design / "base_plate" / "notes.md").write_text(text, encoding="utf-8")
        record(tree, third.ok)
    assert [version["n"] for version in json.loads(index_path.read_text())["versions"]] == [5, 6]
    assert not (design / HISTORY_DIR / "0004").exists()


def test_an_error_during_the_checks_fails_the_build_instead_of_leaving_the_last_verdict(
    design: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    assert main(["build", str(design)]) == 0

    def crash(*_) -> None:
        raise AttributeError("'Face' object has no attribute 'volume'")

    monkeypatch.setattr("tcad.pipeline._check_interference", crash)
    capsys.readouterr()
    assert main(["build", str(design), "--json"]) == 3
    printed = json.loads(capsys.readouterr().out)
    saved = json.loads((design / "build" / "report.json").read_text(encoding="utf-8"))
    brief = json.loads((design / "build" / "brief.json").read_text(encoding="utf-8"))
    # The CLI adds the visual review and retention guidance after saving the report.
    assert "visual_review" not in saved and "retention" not in saved
    assert printed == {
        **saved,
        "visual_review": {"status": "unavailable", "error": "No current model for visual inspection"},
        "retention": [],
    }
    assert (saved["verdict"], brief["verdict"], brief["ok"]) == ("failed", "failed", False)
    [engine] = [row for row in saved["checks"] if row["kind"] == "engine"]
    assert engine["detail"] == (
        "the build stopped with an error while checking the mounts, connections, overlaps and fasteners, "
        "so the checks after that did not run: AttributeError: 'Face' object has no attribute 'volume'"
    )
    assert saved["not_checked"] and not (design / "build" / "model.glb").exists()
    assert json.loads((design / HISTORY_DIR / INDEX_FILE).read_text())["versions"][-1]["verdict"] == "failed"

    # Design code that exits or hangs fails its piece's rebuild.
    monkeypatch.undo()
    edit(design / "bracket" / "model.py", "def build() -> Model:\n", "def build() -> Model:\n    raise SystemExit(0)\n")
    report, _ = run(design)
    assert report.to_json()["verdict"] == "failed" and detail(report, "rebuild:bracket") == "SystemExit: 0"
    assert status(report, "rebuild:base_plate") == "pass"

    monkeypatch.setattr("tcad.pipeline.SOURCE_TIMEOUT_S", 6)
    edit(design / "bracket" / "model.py", "    raise SystemExit(0)\n", "    while True:\n        pass\n")
    report, _ = run(design)
    assert detail(report, "rebuild:bracket").startswith("design code ran longer than 6 s and was stopped while rebuilding ")
    assert json.loads((design / "build" / "report.json").read_text(encoding="utf-8"))["verdict"] == "failed"


def test_what_a_design_is_judged_against_is_pinned_and_a_change_to_it_stays_open(design: Path, capsys: pytest.CaptureFixture[str]) -> None:
    def built(*flags: str) -> tuple[int, dict]:
        code = main(["build", str(design), "--json", *flags])
        out = capsys.readouterr().out
        return code, json.loads(out) if out else {}

    code, first = built()
    assert code == 0
    # A tighter budget is refused against the pinned reference, and the brief stops showing a
    # verdict that was reached against the old budget.
    plate = design / "base_plate" / "subsystem.yaml"
    edit(plate, "mass_g: 80", "mass_g: 1")
    assert main(["build", str(design), "--expect-requirements", first["requirements_sha256"]]) == 2
    assert "requirements changed since the reference build" in capsys.readouterr().err
    assert main(["validate", str(design)]) == 0
    capsys.readouterr()
    brief = json.loads((design / "build" / "brief.json").read_text(encoding="utf-8"))
    assert (brief["ok"], brief["verdict"], brief["summary"]) == (None, None, [])
    assert brief["open"][0].startswith("What this design is judged against changed after its last build")

    # Unpinned, the change shows until it is adopted, and loosening it past the original cannot hide it.
    code, failed = built()
    assert code == 1 and "mass_g budget of base_plate 80 to 1" in failed["open"][0]
    edit(plate, "mass_g: 1", "mass_g: 8000")
    for _ in range(2):
        code, loosened = built()
        assert code == 0 and "mass_g budget of base_plate 80 to 8000" in loosened["open"][0]
        assert loosened["verdict"] == "incomplete"
    code, adopted = built("--expect-requirements", loosened["requirements_sha256"])
    assert not any("Requirements changed" in line for line in adopted["open"])

    # A reference saved before this fingerprint covered budgets and ratings asks for one review.
    state_path = design / "build" / "state.json"
    state = json.loads(state_path.read_text(encoding="utf-8"))
    state_path.write_text(json.dumps({**{k: v for k, v in state.items() if k != "criteria"}, "requirements_sha256": "0" * 64}), encoding="utf-8")
    assert any(line.startswith("This is the first build to record budgets") for line in built()[1]["open"])
    assert not any(line.startswith("This is the first build to record budgets") for line in built()[1]["open"])

    # What the design is judged against, and what a redesign may change.
    reference = fingerprint(criteria(load_design(design)))
    add_slab(design, "shelf")
    connect(design, "{id: shelf_on_plate, put: shelf, onto: base_plate/face:top, hinge: {at_mm: [0, 30, 6], axis: [1, 0, 0], range_deg: [-90, 0], hold: free}}")
    assert fingerprint(criteria(load_design(design))) == reference
    judged = [
        (design / "design.yaml", "  mass_g: 150\n", "  mass_g: 9000\n"),
        (design / "design.yaml", "max: 55", "max: 60"),
        (design / "design.yaml", "subsystems:", "printer_bed_mm: [100, 100, 100]\nsubsystems:"),
        (design / "bracket" / "subsystem.yaml", "rating: 6,", "rating: 3,"),
        (design / "bracket" / "subsystem.yaml", "rating: 2,", "rating: 1,"),
        (design / "design.yaml", "hold: free}", "hold: free, clearance_mm: 0.1}"),
        (design / "design.yaml", "hold: free}", "drive: {name: motor, torque_n_mm: 5, safety_factor: 1}}"),
        (design / "design.yaml", "hold: free}", "hold: free, load: {mass_g: 10, at_mm: [0, 0, 0]}}"),
    ]
    redesigned = [
        (design / "design.yaml", "  mass_g: 150\n", "  mass_g: 150.0\n"),
        (design / "design.yaml", "range_deg: [-90, 0]", "range_deg: [-45, 0]"),
        (design / "design.yaml", "hold: free}", "hold: free, clearance_mm: 0.3}"),
        (design / "design.yaml", "hold: free}", "drive: {name: motor, torque_n_mm: 5}}"),
        (design / "bracket" / "model.py", "UPRIGHT_HEIGHT, UPRIGHT_THICKNESS = 40, 5", "UPRIGHT_HEIGHT, UPRIGHT_THICKNESS = 70, 8"),
        (design / "bracket" / "subsystem.yaml", "density_g_cm3: 2.70", "density_g_cm3: 1.24"),
    ]
    for changes, rows in ((True, judged), (False, redesigned)):
        for path, old, new in rows:
            edit(path, old, new)
            assert (fingerprint(criteria(load_design(design))) != reference) == changes, new
            edit(path, new, old)


def test_the_plan_asks_what_the_design_and_each_piece_are_for_and_how_each_is_made(design: Path) -> None:
    report, tree = run(design)
    gaps = {check.id: check.detail for check in report.checks if check.kind == "plan"}
    # The example says what it and its pieces are for; aluminium needs a workshop, so that is said.
    assert gaps == {
        "made:base_plate": "made from Aluminium 6061-T6 in a workshop, not on a home printer",
        "made:bracket": "made from Aluminium 6061-T6 in a workshop, not on a home printer",
    }
    text = design_plan(tree)
    assert text.startswith("Bracket bolted to a base plate: Holds a part out from a wall")
    assert "  bracket (L bracket, Aluminium 6061-T6, made in a workshop, harm if it breaks 6/10): Holds the load out at a right angle." in text
    assert report.ok
    assert report.to_json()["verdict"] == "incomplete"
    assert "Last build: verification incomplete" in text

    design_file = design / "design.yaml"
    design_file.write_text("\n".join(line for line in design_file.read_text(encoding="utf-8").splitlines() if not line.startswith("purpose:")), encoding="utf-8")
    edit(design / "bracket" / "subsystem.yaml", "  made: workshop\n", "")
    report, _ = run(design)
    gaps = {check.id: check.detail for check in report.checks if check.kind == "plan"}
    assert gaps["purpose"] == "no `purpose` in design.yaml: say what the design is for and what does the work"
    assert gaps["made:bracket"].startswith("Aluminium 6061-T6 cannot be printed at home: set `made: buy`")
    assert all(check.status == "not_checked" for check in report.checks if check.kind == "plan")
    assert report.ok


def test_loose_cup_lift_stays_bounded_and_detects_lost_support(tmp_path: Path) -> None:
    if not (EXAMPLE.parents[2] / "packages/workbench-viewer/node_modules/three").exists():
        pytest.skip("requires the installed viewer workspace")
    arm = shutil.copytree(EXAMPLE.parent / "robot_arm", tmp_path / "arm", ignore=shutil.ignore_patterns("build", ".history"))
    path = arm / "design.yaml"
    edit(path, "torque_n_mm: 59", "torque_n_mm: 176")
    edit(path, "    put: cup", "    contact: true\n    put: cup")
    edit(path, "      hold_s: 1", "      hold_s: 1\n      require_contact: true\n      max_support_slip_mm: 2")
    report, _ = run(arm)
    hold = report.requirements[2]
    assert hold["status"] == "fail", hold["detail"]
    assert not hold["criteria"]["require_contact"]
    assert not hold["criteria"]["max_support_slip_mm"]
    assert hold["measurement"]["max_base_slip_mm"] < 100
    assert 0 < hold["measurement"]["unsupported_steps"] <= hold["steps_run"]
    brief = json.loads((arm / "build/brief.json").read_bytes())
    for row in report.requirements[1:3]:
        simulation = next(run for run in brief["simulations"] if run["id"] == row["id"])
        for trial, scored in zip(simulation["trials"], (row, row["refinement"]), strict=True):
            assert trial["timeline"] == scored["timeline"]
            timeline = trial["timeline"]
            samples = timeline["rise_samples_mm"]
            assert len(samples) <= 99 and samples[0] == [0, 0]
            assert samples[-1] == [scored["steps_run"], scored["measurement"]["final_mm"]]
            assert [scored["measurement"]["peak_step"], scored["measurement"]["peak_mm"]] in samples
            if row is hold:
                assert min(mm for step, mm in samples if step >= timeline["deadline_step"]) == scored["measurement"]["min_hold_mm"]


def test_empty_battery_cannot_inherit_a_passing_benchmark(tmp_path: Path) -> None:
    import yaml
    from tcad.pipeline import criteria, fingerprint

    if not (shutil.which("vp") or shutil.which("node")) or not (
        EXAMPLE.parents[2] / "packages/workbench-viewer/node_modules/three"
    ).exists():
        pytest.skip("requires the installed viewer workspace")
    root = shutil.copytree(EXAMPLE.parent / "computer_box", tmp_path / "lift",
                           ignore=shutil.ignore_patterns("build", ".history", ".tcad"))
    path = root / "design.yaml"
    spec = yaml.safe_load(path.read_bytes())
    del spec["mounted"]
    joint = spec["connections"][0]
    del joint["hinge"]
    joint["slide"] = dict(axis=[0, 0, 1], range_mm=[0, 50], drive=dict(name="linear", force_n=10, speed_mm_s=100))
    spec["simulation_controller"].update(ticks=60, states=[dict(target=50, when="after_ticks", value=60, next=0)])
    spec["simulation_power"] = dict(max_current_a=3,
        actuators=[dict(joint=joint["id"], rated_voltage_v=6, idle_current_a=0.1, stall_current_a=2)],
        battery=dict(full_voltage_v=6, empty_voltage_v=4, cutoff_v=4.2, initial_soc=0, capacity_ah=1, internal_resistance_ohm=0.2))
    spec["requirements"] = [dict(id="REQ-LIFT", statement="Lift using installed power", metric="peak_lift_mm",
                                  min=40, scenario=dict(piece="pointer", min_mass_g=0.1, within_s=1))]
    path.write_text(yaml.safe_dump(spec))
    report, _ = run(root)
    row, = report.requirements
    assert report.to_json()["verdict"] == "failed", row
    assert row["execution"] == "configured"
    for trial in (row, row["refinement"]):
        assert trial["status"] == "fail" and trial["measurement"]["peak_mm"] < 1
    for trial in (row["benchmark"], row["benchmark"]["refinement"]):
        assert trial["status"] == "pass" and trial["measurement"]["peak_mm"] > 40
    spec["simulation_power"]["battery"]["initial_soc"] = 1
    path.write_text(yaml.safe_dump(spec))
    charged = load_design(root)
    assert fingerprint(criteria(charged)) != report.requirements_sha256
    from tcad.lift import check_lift
    mismatch, _ = check_lift(charged, charged.spec.requirements[0], root / "build/model.glb")
    assert mismatch["status"] == "not_checked" and "inputs differ" in mismatch["detail"]
    powered, _ = run(root)
    assert powered.requirements[0]["status"] == "pass", powered.requirements
    assert any("simulation_power" in reason for reason in powered.open)

    spec["simulation_power"]["battery"]["initial_soc"] = 0
    spec["simulation_forces"] = [dict(piece="pointer", force_n=[0, 0, 0.03], duration_s=1)]
    path.write_text(yaml.safe_dump(spec))
    blocked, tree = run(root)
    row, = blocked.requirements
    assert row["status"] == "not_checked" and "allow_external_loads" in row["detail"]
    tree.spec.requirements[0].scenario.allow_external_loads = True
    assisted, _ = check_lift(tree, tree.spec.requirements[0], root / "build/model.glb")
    assert assisted["external_loads"] and assisted["status"] == "pass", assisted
    assert "No self-powered claim" in assisted["detail"]


def test_arm_redesign_keeps_the_same_lift_objective(tmp_path: Path) -> None:
    if not (shutil.which("vp") or shutil.which("node")) or not (
        EXAMPLE.parents[2] / "packages/workbench-viewer/node_modules/three"
    ).exists():
        pytest.skip("requires the installed viewer workspace")
    arm = shutil.copytree(EXAMPLE.parent / "robot_arm", tmp_path / "arm", ignore=shutil.ignore_patterns("build", ".history"))
    weak, _ = run(arm)
    lift = weak.requirements[1]
    assert lift["status"] == "fail" and lift["value"] < 1
    assert lift["evidence"]["method"] == "time_step_refinement"
    assert lift["evidence"]["physically_validated"] is False
    assert weak.to_json()["verdict"] == "failed"
    path = arm / "design.yaml"
    stronger = path.read_text(encoding="utf-8").replace("5 g micro servo, torque_n_mm: 59", "SG90 micro servo, torque_n_mm: 176")
    path.write_text(stronger, encoding="utf-8")
    with pytest.raises(SchemaError, match="physics changed"):
        run(arm, expect_physics="0" * 64)
    revised, _ = run(arm, expect_requirements=weak.requirements_sha256, expect_physics=weak.physics_sha256)
    assert revised.physics_manifest["viewer/physics.ts"] != "unavailable"
    assert revised.physics_manifest["viewer/drive.ts"] != "unavailable"
    assert revised.physics_manifest["viewer/backlash.ts"] != "unavailable"
    assert revised.physics_manifest["viewer/jointResistance.ts"] != "unavailable"
    assert revised.physics_manifest["inertia.py"] != "unavailable"
    for module in ("support", "effectiveMass", "contactFilter", "inertia", "pose"):
        assert revised.physics_manifest[f"viewer/{module}.ts"] != "unavailable"
    assert revised.physics_manifest["viewer/protocol.json"] != "unavailable"
    lift = revised.requirements[1]
    # Both rates clear the target. The free base tips, so peak height is
    # sensitive to the integration step even when the two criteria agree.
    assert status(revised, "drive:shoulder") == "pass"
    assert all(lift["criteria"].values()) and all(lift["refinement"]["criteria"].values())
    delta = abs(lift["measurement"]["peak_mm"] - lift["refinement"]["measurement"]["peak_mm"])
    assert lift["height_sensitivity"]["tolerance_mm"] == 1
    if delta > 1:
        assert lift["status"] == "not_checked" and lift["numerical_check"] == "uncertain"
        assert lift["value"] is None and "input_sensitivity" not in lift
    else:
        assert lift["status"] == "pass" and lift["numerical_check"] == "criteria_agree"
    assert lift["solver"]["parameters"]["substeps_per_tick"] == 9
    # Doubling the sampling rate must also halve the integration step here.
    assert lift["refinement"]["solver"]["parameters"]["substeps_per_tick"] == 9
    assert lift["solver"]["excluded_contacts"] == []
    assert any("collision proxies" in line and "forearm" in line for line in lift["assumptions"])
    assert lift["refinement"]["step_hz"] == 480 and lift["refinement"]["measurement"]["peak_mm"] > 90
    assert lift["solver"]["parameters"]["cad_inertia_version"] == 2
    assert lift["solver"]["parameters"]["linear_drive_version"] == 1
    assert lift["measurement"]["mass_g"] >= 50
    assert lift["measurement"]["final_mm"] < lift["measurement"]["peak_mm"]
    # What ran comes from the worker's answer, not the engine's own constants.
    assert lift["protocol"] == "alberti.lift/4" and lift["step_hz"] == 240 and lift["steps_run"] == lift["steps"]
    assert lift["solver"]["name"] == "rapier3d-compat" and lift["solver"]["node"].startswith("v")
    # The cup only rests on the forearm, so a lift result cannot be a clean pass.
    assert any("cup is held fixed to forearm" in line for line in revised.open)
    hold = revised.requirements[2]
    assert hold["status"] == "fail"
    assert hold["numerical_check"] == "criteria_agree" and not hold["refinement"]["criteria"]["min_hold_mm"]
    assert not hold["criteria"]["max_tilt_deg"]
    assert not hold["criteria"]["min_hold_mm"]
    assert revised.to_json()["verdict"] == "failed"

    # Isolate the drive from base recoil for a repeatable passing peak and speed probe.
    path.write_text(stronger + "\nmounted: clamped to the desk\n", encoding="utf-8")
    mounted, _ = run(arm)
    peak = mounted.requirements[1]
    assert peak["status"] == "pass" and peak["numerical_check"] == "criteria_agree"
    assert abs(peak["measurement"]["peak_mm"] - peak["refinement"]["measurement"]["peak_mm"]) < 1
    assert any("physical_sources" in reason for reason in mounted.open)
    probe, = peak["input_sensitivity"]
    assert probe["parameter"] == "speed" and probe["factor"] == 0.9
    assert probe["model_sha256"] != peak["model_sha256"]
    assert "delta_mm" in probe["height_sensitivity"]
    path.write_text(stronger.replace("min: 40", "min: 1"), encoding="utf-8")
    with pytest.raises(SchemaError, match="requirements changed"):
        run(arm, expect_requirements=weak.requirements_sha256)
    changed, _ = run(arm)
    assert any("Requirements changed" in line for line in changed.open)
    accepted, _ = run(arm, expect_requirements=changed.requirements_sha256)
    assert not any("Requirements changed" in line for line in accepted.open)

    # An extra load rides on the forearm, so the shoulder must hold it too.
    edit(path, "hold: free", "hold: free\n      load: {mass_g: 200, at_mm: [0, 0, 0]}")
    loaded, _ = run(arm)
    assert status(loaded, "drive:shoulder") == "fail"
    assert loaded.requirements[1]["status"] == "not_checked"


ARM_JOINTS = [
    {"id": "shoulder", "kind": "hinge", "piece": "upper_arm", "moves": ["upper_arm", "forearm", "cup"], "range": [-20, 90], "drive": "servo"},
    {"id": "elbow", "kind": "hinge", "piece": "forearm", "moves": ["forearm", "cup"], "range": [-60, 90], "drive": None},
]


def arm_model(path: Path, cup_g: float = 52.62, joints: list[dict] = ARM_JOINTS, support: str | None = None) -> Path:
    """A stand-in build of the robot arm: a 10 mm cube for each piece, about 87 mm of reach in all."""
    from tcad.glb import FaceMesh, PartMesh, write_glb

    cube = [(x, y, z) for x in (0, 10) for y in (0, 10) for z in (0, 10)]
    parts = [
        PartMesh(name, [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], (0.5, 0.5, 0.5),
                 {"subsystem": name, "mass_g": cup_g if name == "cup" else 20.0, "center_of_mass_mm": [5, 5, 5],
                  **({"contact": True, "support_id": support} if support and name == "cup" else {})},
                 [FaceMesh(cube, [(0, 1, 2)], {"id": f"{name}/face:side"})])
        for name in ("base", "shoulder", "upper_arm", "forearm", "cup")
    ]
    write_glb(path, parts, {"design": "robot_arm", "units": "mm", "joints": joints, "mounted": None})
    return path


def test_static_and_motion_gravity_agree():
    from tcad.lift import _PROTOCOL
    from tcad.pipeline import _G

    assert json.loads(_PROTOCOL.read_bytes())["gravity_m_s2"] == _G


def fake_worker(measurements: dict, tamper=lambda response: None):
    """Answers like the viewer's worker, echoing the request, after `tamper` changes the answer."""
    from tcad.lift import _PROTOCOL
    shared = json.loads(_PROTOCOL.read_bytes())
    params = {**shared["versions"], **shared["controller"], **shared["numerics"],
              "gravity_m_s2": shared["gravity_m_s2"], "min_sweep_s": shared["min_sweep_s"],
              "substeps_per_tick": 9,
              "height_pgs_4_mm": measurements.get("min_hold_mm", measurements["peak_mm"]),
              "height_pgs_16_mm": measurements.get("min_hold_mm", measurements["peak_mm"])}

    def answer(request: dict) -> bytes:
        request = json.loads(json.dumps(request))
        sampling = request["sampling"]
        response = {
            **request, "model": {"sha256": request["model"]["sha256"]},
            "sampling": {**sampling, "steps_run": sampling["steps"] + sampling["hold_steps"]},
            "solver": {"excluded_contacts": [], "name": "fake", "version": "0", "node": "v0", "platform": "test", "parameters": params},
            "measurements": measurements,
        }
        tamper(response)
        return json.dumps(response).encode()
    return answer


LIFTED = {"base_tilt": {"max_deg": 3, "max_step": 30, "final_deg": 0.1}, "peak_mm": 65, "final_mm": 55, "peak_step": 60, "mass_g": 52.62}
HELD = {"peak_mm": 45, "final_mm": 50, "peak_step": 120, "mass_g": 52.62,
        "min_hold_mm": 40, "max_tilt_deg": 5, "max_base_tilt_deg": 2,
        "max_lateral_mm": 20, "max_base_slip_mm": 1, "max_rotation_deg": 30, "max_base_rotation_deg": 4,
        "max_hold_speed_mm_s": 40, "max_hold_spin_deg_s": 2, "max_support_slip_mm": None, "unsupported_steps": None}


def test_peak_lift_checks_transient_base_tilt_even_when_base_recovers(monkeypatch, tmp_path):
    from tcad import lift

    tree = load_design(EXAMPLE.parent / "robot_arm")
    objective = tree.spec.requirements[1]
    objective.scenario.max_base_tilt_deg = 2
    model = arm_model(tmp_path / "arm.glb")
    monkeypatch.setattr(lift, "_run_worker", fake_worker(LIFTED))
    row, _ = lift.check_lift(tree, objective, model)
    assert row["status"] == "fail" and row["criteria"]["peak_mm"] and not row["criteria"]["max_base_tilt_deg"]
    monkeypatch.setattr(lift, "_run_worker", fake_worker({**LIFTED, "base_tilt": None}))
    assert lift.check_lift(tree, objective, model)[0]["status"] == "not_checked"


def test_disputed_peak_never_passes_lift(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    from tcad import lift

    tree = load_design(EXAMPLE.parent / "robot_arm")
    def disagree(response):
        if response["sampling"]["step_hz"] == 480:
            response["measurements"] = {**LIFTED, "peak_mm": 39, "final_mm": 30}

    monkeypatch.setattr(lift, "_run_worker", fake_worker(LIFTED, disagree))
    row, _ = lift.check_lift(tree, tree.spec.requirements[1], arm_model(tmp_path / "arm.glb"))
    assert row["status"] == "not_checked" and row["value"] is None
    assert row["numerical_check"] == "uncertain" and row["refinement"]["status"] == "fail"
    assert row["height_sensitivity"]["delta_mm"] == 26

    def under_refine(response):
        if response["sampling"]["step_hz"] == 480:
            response["solver"]["parameters"]["substeps_per_tick"] = 5

    # Even identical peaks cannot establish agreement if the finer worker
    # only increased integration from 2160 to 2400 steps per second.
    monkeypatch.setattr(lift, "_run_worker", fake_worker(LIFTED, under_refine))
    row, _ = lift.check_lift(tree, tree.spec.requirements[1], arm_model(tmp_path / "coarse.glb"))
    assert row["status"] == "not_checked" and row["value"] is None
    assert row["numerical_check"] == "uncertain"
    assert "too few integration substeps" in row["refinement"]["detail"]

    def unstable_constraint(response):
        if response["sampling"]["step_hz"] == 480:
            response["solver"]["parameters"]["height_pgs_16_mm"] = LIFTED["peak_mm"] - 2

    monkeypatch.setattr(lift, "_run_worker", fake_worker(LIFTED, unstable_constraint))
    row, _ = lift.check_lift(tree, tree.spec.requirements[1], arm_model(tmp_path / "sensitive.glb"))
    assert row["status"] == "not_checked" and row["height_sensitivity"]["delta_mm"] == 2
    assert "constraint passes" in row["detail"]

    def near_target(response):
        response["solver"]["parameters"]["height_pgs_4_mm"] = 39.9

    borderline = {**LIFTED, "peak_mm": 40.1, "final_mm": 38}
    monkeypatch.setattr(lift, "_run_worker", fake_worker(borderline, near_target))
    row, _ = lift.check_lift(tree, tree.spec.requirements[1], arm_model(tmp_path / "borderline.glb"))
    assert row["height_sensitivity"]["within_tolerance"]
    assert row["status"] == "not_checked" and "below the required height" in row["detail"]


def test_lift_distinguishes_criteria_agreement_from_height_sensitivity(monkeypatch, tmp_path):
    from tcad import lift

    tree = load_design(EXAMPLE.parent / "robot_arm")
    model = arm_model(tmp_path / "arm.glb")
    for index, readings, field, delta in [(1, LIFTED, "peak_mm", 5), (2, HELD, "min_hold_mm", 1)]:
        def refine(response):
            if response["sampling"]["step_hz"] == 480:
                response["measurements"] = {**readings, field: readings[field] + delta}

        monkeypatch.setattr(lift, "_run_worker", fake_worker(readings, refine))
        row, _ = lift.check_lift(tree, tree.spec.requirements[index], model)
        assert row["status"] == ("pass" if delta <= 1 else "not_checked")
        assert row["numerical_check"] == ("criteria_agree" if delta <= 1 else "uncertain")
        assert row["height_sensitivity"] == {"delta_mm": delta, "tolerance_mm": 1, "within_tolerance": delta <= 1}
        assert ("above the 1 mm tolerance" in row["detail"]) == (delta > 1)

    def slip(response):
        if response["sampling"]["step_hz"] == 480:
            response["measurements"] = {**HELD, "max_base_slip_mm": 5.75}

    hold = tree.spec.requirements[2]
    scenario = hold.scenario.model_copy(update={"max_base_slip_mm": 10})
    monkeypatch.setattr(lift, "_run_worker", fake_worker({**HELD, "max_base_slip_mm": 2.15}, slip))
    row, _ = lift.check_lift(tree, hold.model_copy(update={"scenario": scenario}), model)
    assert row["status"] == "not_checked" and "max_base_slip_mm varies" in row["detail"]


@pytest.mark.parametrize("excluded_hz", [240, 480])
def test_excluded_contacts_block_lift_pass_without_erasing_failures(monkeypatch, tmp_path, excluded_hz):
    from tcad import lift

    tree = load_design(EXAMPLE.parent / "robot_arm")
    model = arm_model(tmp_path / "arm.glb")
    pair = {"a": "upper_arm", "b": "forearm", "overlap_mm": 2.5}

    def exclude(response):
        if response["sampling"]["step_hz"] == excluded_hz:
            response["solver"]["excluded_contacts"].append(pair)

    for index, readings in [(1, LIFTED), (2, HELD)]:
        monkeypatch.setattr(lift, "_run_worker", fake_worker(readings, exclude))
        row, _ = lift.check_lift(tree, tree.spec.requirements[index], model)
        assert row["status"] == "not_checked" and row["value"] is None
        assert "excluded" in row["detail"] and row["numerical_check"] == "criteria_agree"
        trial = row if excluded_hz == 240 else row["refinement"]
        assert trial["solver"]["excluded_contacts"] == [pair]

    monkeypatch.setattr(lift, "_run_worker", fake_worker({**HELD, "min_hold_mm": 30}, exclude))
    row, _ = lift.check_lift(tree, tree.spec.requirements[2], model)
    assert row["status"] == "fail" and not row["criteria"]["min_hold_mm"]


def test_lift_pose_and_support_limits(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    from tcad import lift

    tree = load_design(EXAMPLE.parent / "robot_arm")
    hold = tree.spec.requirements[2]
    model = arm_model(tmp_path / "model.glb")
    for key in ("max_lateral_mm", "max_base_slip_mm", "max_rotation_deg", "max_base_rotation_deg",
                "max_hold_speed_mm_s", "max_hold_spin_deg_s"):
        scenario = hold.scenario.model_copy(update={key: HELD[key]})
        trial = hold.model_copy(update={"scenario": scenario})
        monkeypatch.setattr(lift, "_run_worker", fake_worker(HELD))
        assert lift.check_lift(tree, trial, model)[0]["criteria"][key]
        monkeypatch.setattr(lift, "_run_worker", fake_worker({**HELD, key: HELD[key] + 1}))
        row, _ = lift.check_lift(tree, trial, model)
        assert row["status"] == "fail" and not row["criteria"][key] and key in row["detail"]

    trial = hold.model_copy(update={"scenario": hold.scenario.model_copy(
        update={"require_contact": True, "max_support_slip_mm": 1})})
    assert lift.check_lift(tree, trial, model)[0]["status"] == "not_checked"
    tree.spec.connections[-1].contact = True
    model = arm_model(tmp_path / "loose.glb", support="forearm")
    wrong = arm_model(tmp_path / "wrong.glb", support="base")
    assert lift.check_lift(tree, trial, wrong)[0]["status"] == "not_checked"
    for count, slip, status in [(0, 1, "pass"), (1, 0, "fail"), (0, 2, "fail"),
                                (None, 0, "not_checked"), (999999, 0, "not_checked"), (0, None, "not_checked")]:
        monkeypatch.setattr(lift, "_run_worker", fake_worker({**HELD, "unsupported_steps": count, "max_support_slip_mm": slip}))
        row, _ = lift.check_lift(tree, trial, model)
        assert row["status"] == status, row
        if status == "pass":
            probe, = row["input_sensitivity"]
            assert probe["parameter"] == "surface_friction" and probe["status"] == "pass"
            assert probe["inputs"] == {"cup": 0.5, "forearm": 0.5}
            assert probe["model_sha256"] != row["model_sha256"]
            assert tree.by_id()["cup"].spec.surface_friction is None
        if status == "fail":
            assert row["criteria"]["min_hold_mm"]
            assert not row["criteria"]["require_contact" if count else "max_support_slip_mm"]


def test_unavailable_physics_never_passes_a_lift(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    from tcad import lift

    tree = load_design(EXAMPLE.parent / "robot_arm")
    objective, hold = tree.spec.requirements[1:3]
    model = arm_model(tmp_path / "model.glb")
    stale = arm_model(tmp_path / "stale.glb", joints=[{**ARM_JOINTS[0], "backlash": 2}, *ARM_JOINTS[1:]])
    refused, _ = lift.check_lift(tree, objective, stale)
    assert refused["status"] == "not_checked" and "backlash differs" in refused["detail"]
    monkeypatch.setattr(lift, "_RUNNER", tmp_path / "missing.ts")
    assert lift.check_lift(tree, objective, model)[0]["status"] == "not_checked"
    assert lift.check_lift(tree, objective, tmp_path / "unbuilt.glb")[0]["status"] == "not_checked"
    monkeypatch.setattr(lift, "_run_worker", fake_worker({**LIFTED, "peak_mm": 30, "final_mm": 25}))
    row, open_ = lift.check_lift(tree, objective, model)
    assert row["status"] == "fail" and row["solver"]["name"] == "fake" and row["step_hz"] == 240
    assert open_ == ("In the lift simulation cup is held fixed to forearm, though nothing fastens them; "
                     "whether they stay put while it moves is not checked.")
    monkeypatch.setattr(lift, "_run_worker", fake_worker({**LIFTED, "mass_g": 49}))
    assert lift.check_lift(tree, objective, arm_model(tmp_path / "light.glb", cup_g=49))[0]["status"] == "fail"
    monkeypatch.setattr(lift, "_run_worker", fake_worker(LIFTED))
    assert lift.check_lift(tree, hold, model)[0]["detail"].startswith("protocol mismatch")
    monkeypatch.setattr(lift, "_run_worker", fake_worker(HELD))
    assert lift.check_lift(tree, hold, model)[0]["status"] == "pass"
    for field, value in (("min_hold_mm", 39), ("max_tilt_deg", 6), ("max_base_tilt_deg", 3)):
        monkeypatch.setattr(lift, "_run_worker", fake_worker({**HELD, field: value}))
        row, _ = lift.check_lift(tree, hold, model)
        assert row["status"] == "fail" and not row["criteria"][field]

    from tcad.schema import Working

    shoulder = next(c.hinge for c in tree.spec.connections if c.id == "shoulder")
    assert shoulder is not None
    shoulder.friction_n_mm = 0
    refused, _ = lift.check_lift(tree, hold, model)
    assert refused["status"] == "not_checked" and "resistance differs" in refused["detail"]
    shoulder.friction_n_mm = None
    shoulder.working = Working(against="cable drag", torque_n_mm=55, basis="estimate")
    refused, _ = lift.check_lift(tree, hold, model)
    assert refused["status"] == "not_checked" and "working load on shoulder" in refused["detail"]


@pytest.mark.parametrize("tamper", [
    lambda response: response.update(protocol="alberti.lift/5"),
    lambda response: response["sampling"].update(step_hz=120),
    lambda response: response["sampling"].update(steps_run=119),
    lambda response: response["units"].update(length="m"),
    lambda response: response.update(frame="glTF, Y up"),
    lambda response: response["model"].update(sha256="0" * 64),
    lambda response: response["scenario"].update(piece="forearm"),
    lambda response: response.update(temperature_c=20),
    lambda response: response["solver"].pop("version"),
    lambda response: response["solver"]["parameters"].update(drive_stiffness_rad_s=0),
    lambda response: response["solver"]["parameters"].update(solver_iterations=1),
    lambda response: response["solver"]["parameters"].pop("gravity_m_s2"),
    lambda response: response["solver"]["parameters"].update(min_sweep_s=1),
    lambda response: response["solver"]["parameters"].update(free_damping_per_s=0),
    lambda response: response["solver"]["parameters"].pop("chain_pgs_iterations"),
    lambda response: response["solver"]["parameters"].update(chain_substeps=2),
    lambda response: response["solver"]["parameters"].pop("free_chain_small_steps"),
    lambda response: response["solver"]["parameters"].update(free_chain_min_hz=1000),
    lambda response: response["solver"]["parameters"].pop("coordinate_frame_version"),
    lambda response: response["solver"]["parameters"].pop("height_pgs_16_mm"),
    lambda response: response["solver"]["parameters"].pop("slide_substeps"),
    lambda response: response["solver"].pop("excluded_contacts"),
    lambda response: response["solver"]["parameters"].pop("compound_collision_version"),
    lambda response: response["solver"]["parameters"].update(compound_collision_version=2),
    lambda response: response["solver"]["parameters"].pop("scheduled_load_version"),
    lambda response: response["solver"]["parameters"].update(scheduled_load_version=4),
    lambda response: response["solver"]["parameters"].update(scheduled_load_version=3),
    lambda response: response["solver"]["parameters"].pop("controller_position_version"),
    lambda response: response["solver"]["parameters"].pop("joint_limit_version"),
    lambda response: response["solver"]["parameters"].update(joint_limit_version=3),
    lambda response: response["solver"]["parameters"].update(joint_limit_version=2),
    lambda response: response["solver"]["parameters"].update(joint_limit_version=1),
    lambda response: response["solver"]["parameters"].update(scheduled_load_version=2),
    lambda response: response["solver"]["parameters"].pop("actuator_supply_version"),
    lambda response: response["solver"]["parameters"].update(actuator_supply_version=2),
    lambda response: response["solver"]["parameters"].pop("bearing_version"),
    lambda response: response["solver"]["parameters"].pop("coupled_inertia_version"),
    lambda response: response["solver"]["parameters"].update(coupled_inertia_version=6),
    lambda response: response["solver"]["parameters"].update(coupled_inertia_version=5),
    lambda response: response["solver"]["parameters"].update(coupled_inertia_version=4),
    lambda response: response["solver"]["parameters"].update(coupled_inertia_version=3),
    lambda response: response["solver"]["parameters"].update(coupled_inertia_version=2),
    lambda response: response["solver"]["parameters"].update(coupled_inertia_version=1),
    lambda response: response["solver"]["parameters"].pop("payload_contact_version"),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=17),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=16),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=15),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=14),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=13),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=12),
    lambda response: response["solver"]["parameters"].pop("cad_inertia_version"),
    lambda response: response["solver"]["parameters"].update(cad_inertia_version=1),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=11),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=10),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=7),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=6),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=5),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=4),
    lambda response: response["solver"]["parameters"].update(substeps_per_tick=1.5),
    lambda response: response["solver"]["parameters"].update(substeps_per_tick=1),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=2),
    lambda response: response["solver"]["parameters"].update(payload_contact_version=3),
    lambda response: response["solver"]["parameters"].pop("backlash_version"),
    lambda response: response["solver"]["parameters"].update(backlash_version=1),
    lambda response: response["solver"]["parameters"].pop("linear_drive_version"),
    lambda response: response["solver"]["parameters"].pop("joint_resistance_version"),
    lambda response: response["solver"]["parameters"].update(joint_resistance_version=9),
    lambda response: response["solver"]["parameters"].update(joint_resistance_version=8),
    lambda response: response["solver"]["parameters"].update(joint_resistance_version=7),
    lambda response: response["solver"]["parameters"].update(joint_resistance_version=6),
    lambda response: response["solver"]["parameters"].update(joint_resistance_version=4),
    lambda response: response["solver"]["parameters"].update(joint_resistance_version=3),
    lambda response: response["solver"]["parameters"].update(joint_resistance_version=2),
    lambda response: response["solver"]["parameters"].update(joint_resistance_version=1),
    lambda response: response["solver"]["parameters"].update(linear_drive_version=2),
    lambda response: response.update(rise_samples_mm=[[0, 0], [response["sampling"]["steps"], -999]]),
    lambda response: response.update(rise_samples_mm=[[i, i] for i in range(100)]),
])
def test_a_lift_answer_that_is_not_what_was_asked_is_not_checked(monkeypatch: pytest.MonkeyPatch, tmp_path: Path, tamper) -> None:
    from tcad import lift

    tree = load_design(EXAMPLE.parent / "robot_arm")
    monkeypatch.setattr(lift, "_run_worker", fake_worker(LIFTED, tamper))
    row, open_ = lift.check_lift(tree, tree.spec.requirements[1], arm_model(tmp_path / "model.glb"))
    assert row["status"] == "not_checked" and row["detail"].startswith("protocol mismatch") and open_ is None
    assert "solver" not in row and "step_hz" not in row


def test_the_engine_refuses_a_viewer_that_speaks_another_lift_protocol(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    from tcad import lift

    shared = json.loads(lift._PROTOCOL.read_text(encoding="utf-8"))
    (tmp_path / "protocol.json").write_text(json.dumps({**shared, "protocol": "alberti.lift/5"}), encoding="utf-8")
    monkeypatch.setattr(lift, "_PROTOCOL", tmp_path / "protocol.json")
    monkeypatch.setattr(lift, "_run_worker", fake_worker(LIFTED))
    tree = load_design(EXAMPLE.parent / "robot_arm")
    row, _ = lift.check_lift(tree, tree.spec.requirements[1], arm_model(tmp_path / "model.glb"))
    assert row["status"] == "not_checked"
    assert row["detail"] == "protocol mismatch: the viewer speaks alberti.lift/5, the engine alberti.lift/4"


@pytest.mark.parametrize(("requirement", "measurements"), [
    (1, {**LIFTED, "peak_mm": 1e300}),
    (1, {**LIFTED, "peak_mm": 90, "final_mm": 0}),
    (1, {**LIFTED, "mass_g": 60}),
    (1, {**LIFTED, "final_mm": 70}),
    (1, {**LIFTED, "peak_step": 121}),
    (1, {**LIFTED, "peak_step": 0}),
    (1, {**LIFTED, "peak_step": 120}),
    (1, {**LIFTED, "peak_mm": 0, "final_mm": -5}),
    (2, {**HELD, "peak_step": 0}),
    (2, {**HELD, "max_tilt_deg": 200}),
    (2, {**HELD, "max_rotation_deg": 0}),
    (2, {**HELD, "max_base_rotation_deg": 0}),
    (2, {**HELD, "max_hold_speed_mm_s": 0}),
    (2, {**HELD, "max_hold_speed_mm_s": 12}),
    (2, {**HELD, "min_hold_mm": -1e9}),
])
def test_an_implausible_lift_measurement_is_not_checked(monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
                                                        requirement: int, measurements: dict) -> None:
    from tcad import lift

    tree = load_design(EXAMPLE.parent / "robot_arm")
    monkeypatch.setattr(lift, "_run_worker", fake_worker(measurements))
    row, _ = lift.check_lift(tree, tree.spec.requirements[requirement], arm_model(tmp_path / "model.glb"))
    assert row["status"] == "not_checked" and row["detail"].startswith("implausible measurement")


def test_a_lift_through_pieces_that_only_rest_stays_open(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    from tcad import lift

    arm = shutil.copytree(EXAMPLE.parent / "robot_arm", tmp_path / "arm", ignore=shutil.ignore_patterns("build", ".history"))
    edit(arm / "design.yaml", "    hinge:\n      at_mm: [70, 6, 0]\n      axis: [0, -1, 0]\n      range_deg: [-60, 90]\n      hold: free\n", "")
    tree = load_design(arm)
    slide = {**ARM_JOINTS[0], "kind": "slide", "range": [0, 50]}
    monkeypatch.setattr(lift, "_run_worker", fake_worker(HELD))
    row, open_ = lift.check_lift(tree, tree.spec.requirements[2], arm_model(tmp_path / "model.glb", joints=[slide]))
    assert row["status"] == "pass"
    assert open_ is not None and "cup is held fixed to forearm, and forearm is held fixed to upper_arm" in open_
    # Nothing between the drive and the payload: nothing is left open.
    driven_cup = [{**slide, "piece": "cup", "moves": ["cup"]}]
    _, open_ = lift.check_lift(tree, tree.spec.requirements[2], arm_model(tmp_path / "cup.glb", joints=driven_cup))
    assert open_ is None


def test_verification_needs_evidence_and_failures_take_priority() -> None:
    report = Report("lift")
    assert report.to_json()["verdict"] == "incomplete"
    report.requirements.append({"status": "pass"})
    assert report.to_json()["verdict"] == "passed"
    report.open.append("Friction is unknown")
    assert report.to_json()["verdict"] == "incomplete"
    report.budgets.append({"status": "fail"})
    assert report.to_json()["verdict"] == "failed"


def test_each_printed_piece_says_how_hard_it_is_to_make_and_a_break_that_could_hurt_is_never_passed(design: Path) -> None:
    bracket = design / "bracket" / "subsystem.yaml"
    edit(bracket, "  name: Aluminium 6061-T6\n  density_g_cm3: 2.70\n  made: workshop\n", "  name: PETG\n  density_g_cm3: 1.27\n")
    report, tree = run(design)
    assert status(report, "make:bracket") == "pass"
    assert report.pieces["bracket"]["made"] == "print"
    assert report.pieces["bracket"]["printing"] in (1, 2)
    assert "risk:bracket" not in {check.id for check in report.checks}
    assert "prints " in design_plan(tree)

    edit(bracket, 'risk: { rating: 6, why: "if it breaks, what it holds falls" }', 'risk: { rating: 8, why: "holds a bike lamp" }')
    report, _ = run(design)
    assert status(report, "risk:bracket") == "not_checked"
    assert "needs a real-world test or a professional's view" in detail(report, "risk:bracket")

    edit(bracket, 'risk: { rating: 8, why: "holds a bike lamp" }', 'risk: { rating: 10, why: "holds a car wheel on" }')
    report, _ = run(design)
    assert status(report, "risk:bracket") == "fail"
    assert "printed plastic" in detail(report, "risk:bracket")
    assert not report.ok

    edit(bracket, 'risk: { rating: 10, why: "holds a car wheel on" }\n', "")
    edit(design / "design.yaml", "schema: tcad/design@0\n", "schema: tcad/design@0\nprinter_bed_mm: [40, 40, 40]\n")
    report, _ = run(design)
    assert status(report, "make:bracket") == "fail"
    assert "split it" in detail(report, "make:bracket")
    assert status(report, "risk:bracket") == "not_checked"
    assert report.pieces["bracket"]["risk"] is None


def test_difficulty_and_harm_pick_the_model_that_designs_each_piece(design: Path) -> None:
    assert designer(risk=2, difficulty=1, split=False) == "small"
    assert designer(risk=5, difficulty=1, split=False) == "standard"
    assert designer(risk=1, difficulty=3, split=False) == "standard"
    assert designer(risk=10, difficulty=1, split=False) == "strongest"
    assert designer(risk=None, difficulty=4, split=False) == "strongest"
    assert designer(risk=10, difficulty=5, split=False) == "split"
    assert designer(risk=10, difficulty=5, split=True) == "strongest"
    assert designer(risk=10, difficulty=None, split=False) is None

    report, tree = run(design)
    assert "difficulty:bracket" not in {check.id for check in report.checks}
    assert "Who designs each piece:\n  a standard model: base_plate, bracket\n" in design_plan(tree)

    edit(design / "bracket" / "subsystem.yaml", 'difficulty: { rating: 2, why: "an L with bolt holes that line up with the plate" }\n', "")
    report, tree = run(design)
    assert detail(report, "difficulty:bracket").startswith("no `difficulty`")
    assert "  difficulty not rated yet: bracket" in design_plan(tree)


PLATE = """from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)


def build() -> Model:
    model = Model()
    plate = Box(44, 24, 3, align=UP) - Box(23.5, 13, 3, align=UP)
    for x in (-13.75, 13.75):
        plate -= Cylinder(0.9, 3, align=UP).moved(Pos(x, 0, 0))
    model.tag("top", plate.faces().sort_by(Axis.Z)[-1])
    model.tag("holes", plate.faces().filter_by(GeomType.CYLINDER))
    model.part = plate
    return model
"""


def test_a_library_servo_bolts_on_and_drives_a_hinge_with_its_datasheet_numbers(tmp_path: Path) -> None:
    root = tmp_path / "servo"
    init_design(root, "servo")
    shutil.rmtree(root / "body")
    (root / "plate").mkdir()
    (root / "plate" / "model.py").write_text(PLATE, encoding="utf-8")
    (root / "plate" / "subsystem.yaml").write_text(
        "schema: tcad/subsystem@0\nid: plate\nname: Servo plate\nsource: model.py\nmaterial: { name: PLA, density_g_cm3: 1.24 }\n"
        "interfaces:\n  - type: mechanical_mount\n    id: mount\n    face: top\n"
        "    bolt_pattern: { hole_diameter_mm: 1.8, holes: holes, positions_mm: [[-13.75, 0, 3], [13.75, 0, 3]] }\n",
        encoding="utf-8",
    )
    (root / "arm").mkdir()
    (root / "arm" / "model.py").write_text(
        "from build123d import Align, Box\n\nfrom tcad import Model\n\n\ndef build() -> Model:\n    model = Model()\n"
        "    model.part = Box(40, 6, 3, align=(Align.CENTER, Align.CENTER, Align.MIN))\n    return model\n",
        encoding="utf-8",
    )
    (root / "arm" / "subsystem.yaml").write_text(
        "schema: tcad/subsystem@0\nid: arm\nname: Arm\nsource: model.py\nmaterial: { name: PLA, density_g_cm3: 1.24 }\n", encoding="utf-8"
    )
    (root / "design.yaml").write_text("schema: tcad/design@0\nid: servo\nname: servo\nsubsystems: [plate, arm]\n", encoding="utf-8")
    assert add_piece(root, catalog()["servo/sg90"].directory) == "sg90"
    assert add_piece(root, catalog()["servo/sg90"].directory) == "sg90_2"
    edit(root / "design.yaml", "subsystems: [plate, arm, sg90, sg90_2]", "subsystems: [plate, arm, sg90]")
    shutil.rmtree(root / "sg90_2")
    edit(root / "design.yaml", "connections: []", """connections:
  - { id: on_plate, a: sg90.mount, b: plate.mount, fasten: { screw: M2, head_on: a } }
  - id: swing
    put: arm
    onto: sg90/face:output
    offset_mm: [15, 0, 0]
    hinge: { about: sg90/face:shaft, range_deg: [-30, 30], drive: { part: sg90 } }""")
    report, tree = run(root)
    # Both tabs' undersides make one mating face, so the servo snaps on with its holes lined up.
    assert status(report, "connection:on_plate") == "pass"
    assert status(report, "fasten:on_plate") == "pass"
    joint = report.joints[0]
    assert (joint["drive"], joint["effort"], joint["speed"]) == ("TowerPro SG90 micro servo", 176.5, 600.0)
    assert "mounting holes" in detail(report, "part:sg90")
    assert report.pieces["sg90"]["made"] == "buy"
    assert "difficulty:sg90" not in {check.id for check in report.checks}
    assert detail(report, "attachment:swing").startswith("no torque path")

    edit(root / "design.yaml", "drive: { part: sg90 }", "drive: { part: plate }")
    with pytest.raises(SchemaError, match="'plate' is not a part from the library"):
        load_design(root)
    edit(root / "design.yaml", "drive: { part: plate }", "drive: { part: sg90, torque_n_mm: 500 }")
    with pytest.raises(SchemaError, match="takes its numbers from that part"):
        load_design(root)


def test_every_library_part_builds_with_its_mounts_whole(tmp_path: Path) -> None:
    root = tmp_path / "library"
    init_design(root, "library")
    parts = catalog()
    for node in parts.values():
        add_piece(root, node.directory)
    report, _ = run(root)
    rows = {check.id: check for check in report.checks}
    for name, node in parts.items():
        piece = node.spec.id
        assert rows[f"rebuild:{piece}"].status == "pass", name
        for interface in node.spec.interfaces:
            row = rows[f"contract:{piece}.{interface.id}"]
            assert row.status == "pass", (name, row.detail)
        assert node.spec.bought.datasheet.startswith("http"), name


LAMP = Path(__file__).parent / "fixtures" / "servo_desk_lamp"
HORN_ARM = Path(__file__).parent / "fixtures" / "horn_arm"
ATTACHED = """connections:
- {id: servo_mount, a: body.mount, b: mg996r.mount, fasten: {screw: M3, nut: true}}
- id: tilt
  a: mg996r.output
  b: mg996r_horn.hub
  fasten: {screw: M3}
  hinge: {about: mg996r/face:shaft, axis: [0, 0, -1], range_deg: [0, 65], drive: {part: mg996r}}
- {id: arm_on_horn, a: mg996r_horn.arms, b: arm.horn, fasten: {screw: M2}}"""


def motion_still_checked(report) -> None:
    for check_id in ("motion:tilt", "print_gap:tilt", "drive:tilt"):
        assert status(report, check_id) == "pass", (check_id, detail(report, check_id))


def test_a_servo_hinge_needs_a_horn_its_centre_screw_and_the_arm_screwed_on(tmp_path: Path) -> None:
    lamp = tmp_path / "lamp"
    shutil.copytree(LAMP, lamp)
    # As an agent made it: the arm rests on the shaft tip, and the hinge alone moves it.
    report, tree = run(lamp)
    motion_still_checked(report)
    assert status(report, "attachment:tilt") == "fail"
    assert detail(report, "attachment:tilt").startswith("no torque path: nothing meshes with mg996r's output spline")
    assert "nothing keeps arm on the shaft" in detail(report, "attachment:tilt")
    assert not report.ok
    for piece in ("mg996r", "arm"):
        (joint,) = selection_context(tree, piece)["subsystem"]["joints"]
        assert joint["attachment_check"]["status"] == "fail"
    assert report.joints[0]["attachment"] == detail(report, "attachment:tilt")

    shutil.rmtree(lamp / "mg996r")
    shutil.rmtree(lamp / "arm")
    shutil.copytree(HORN_ARM, lamp / "arm")
    (lamp / "design.yaml").write_text(
        f"schema: tcad/design@0\nid: {tree.spec.id}\nname: lamp\nsubsystems: [body, arm]\n", encoding="utf-8"
    )
    for part in ("servo/mg996r", "servo/mg996r_horn"):
        add_piece(lamp, catalog()[part].directory)
    edit(lamp / "design.yaml", "connections: []", ATTACHED)
    report, _ = run(lamp)
    motion_still_checked(report)
    assert status(report, "attachment:tilt") == "pass", detail(report, "attachment:tilt")
    assert detail(report, "attachment:tilt").startswith("mg996r -> mg996r_horn -> arm")
    assert report.joints[0]["attachment"] is None

    edit(lamp / "design.yaml", "  fasten: {screw: M3}\n", "")
    report, _ = run(lamp)
    motion_still_checked(report)
    assert detail(report, "attachment:tilt").startswith("nothing holds mg996r_horn on the spline")

    edit(lamp / "design.yaml", "  b: mg996r_horn.hub\n", "  b: mg996r_horn.hub\n  fasten: {screw: M3}\n")
    edit(lamp / "design.yaml", ", fasten: {screw: M2}}", "}")
    report, _ = run(lamp)
    motion_still_checked(report)
    assert detail(report, "attachment:tilt") == "arm is not secured to mg996r_horn: arm_on_horn has no screws. Add `fasten: { screw: M2 }`"


PADDLE = """from build123d import Align, Box

from tcad import Model


def build() -> Model:
    model = Model()
    model.part = Box(4, 30, 60, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return model
"""


def test_a_vertical_paddle_passes_its_gravity_check_while_its_mixing_torque_stays_open(tmp_path: Path) -> None:
    mixer = tmp_path / "mixer"
    init_design(mixer, "Mixer")
    shutil.rmtree(mixer / "body")
    (mixer / "paddle").mkdir()
    (mixer / "paddle" / "model.py").write_text(PADDLE, encoding="utf-8")
    (mixer / "paddle" / "subsystem.yaml").write_text(
        "schema: tcad/subsystem@0\nid: paddle\nname: Paddle\nsource: model.py\nmaterial: { name: PETG, density_g_cm3: 1.27 }\n", encoding="utf-8"
    )
    (mixer / "design.yaml").write_text(
        "schema: tcad/design@0\nid: mixer\nname: Mixer\npurpose: Stirs a bowl with a motor-driven paddle.\n"
        'question: "What\'s the thickest thing you want to mix, and how much at once?"\nsubsystems: [paddle]\n',
        encoding="utf-8",
    )
    add_piece(mixer, catalog()["motor/pololu_micro_100_hp"].directory)
    edit(mixer / "design.yaml", "connections: []", """connections:
- id: spin
  put: paddle
  onto: pololu_micro_100_hp
  hinge:
    about: pololu_micro_100_hp/face:shaft
    range_deg: [0, 360]
    drive: { part: pololu_micro_100_hp }""")

    # Asked, not answered: the brief carries the question and the build says what is still open.
    report, tree = run(mixer)
    assert status(report, "drive:spin") == "pass"
    assert detail(report, "drive:spin").startswith("gravity does not turn paddle")
    assert status(report, "motion:spin") == "pass"
    assert status(report, "work:spin") == "not_checked"
    assert report.ok
    # Free rotation does not keep the paddle on the motor shaft.
    assert status(report, "hinge_retention:spin") == "not_checked"
    capture = detail(report, "hinge_retention:spin")
    assert capture.startswith("Can slide completely off the hinge toward +axis at 0 degrees.")
    capture_warning = f"Paddle: {capture}"
    assert report.summary == [
        "Its centre of mass stays over the footprint at the sampled positions, one joint at a time.",
    ]
    assert report.open == [
        capture_warning,
        "What Paddle works against while it turns is not known, so Pololu 100:1 micro metal gearmotor HP 6V is not checked for the job.",
    ]
    assert detail(report, "question").startswith("waiting on the person's answer")
    brief = json.loads((mixer / "build" / "brief.json").read_text(encoding="utf-8"))
    assert brief["question"] == "What's the thickest thing you want to mix, and how much at once?"
    assert brief["open"] == report.open
    assert brief["verdict"] == report.to_json()["verdict"]
    (joint,) = report.joints
    assert (joint["gearbox_ratio"], joint["via"], joint["full_turn"], joint["motion"]) == (100.37, None, True, "pass")
    assert joint["work"] == {"against": None, "status": "not_checked"}

    design = mixer / "design.yaml"
    design.write_text("".join(line for line in design.read_text(encoding="utf-8").splitlines(keepends=True) if not line.startswith("question:")), encoding="utf-8")
    edit(mixer / "design.yaml", "drive: { part: pololu_micro_100_hp }", """drive: { part: pololu_micro_100_hp }
    working: { against: 500 g of cookie dough, speed_rpm: 60, basis: "measure with a torque gauge in the bowl" }""")
    report, tree = run(mixer)
    assert report.open == [capture_warning, "Torque under 500 g of cookie dough is unverified."]
    plan = design_plan(tree)
    assert "paddle: Pololu 100:1 micro metal gearmotor HP 6V turns it through its built-in 100:1 gearbox, directly." in plan
    assert "The motor choice is provisional" in plan

    # An estimate under the stall torque is still open: stall is not a running torque.
    edit(mixer / "design.yaml", "speed_rpm: 60,", "speed_rpm: 60, torque_n_mm: 120,")
    report, _ = run(mixer)
    assert status(report, "work:spin") == "not_checked"
    assert "A motor cannot run at stall" in detail(report, "work:spin")
    assert status(report, "drive:spin") == "pass"

    edit(mixer / "design.yaml", "torque_n_mm: 120,", "torque_n_mm: 300,")
    report, _ = run(mixer)
    assert status(report, "work:spin") == "fail"
    assert "even at stall" in detail(report, "work:spin")
    # The first estimate only added to what it is judged against; changing it is a change to review.
    assert report.open == [
        "Requirements changed since the reference build (what the design is judged against): working.torque_n_mm on spin 120 to 300. Review the change before accepting it.",
        capture_warning,
        "Torque under 500 g of cookie dough is more than Pololu 100:1 micro metal gearmotor HP 6V gives.",
    ]

    edit(mixer / "design.yaml", "speed_rpm: 60, torque_n_mm: 300,", "speed_rpm: 400,")
    report, _ = run(mixer)
    assert detail(report, "work:spin").startswith("Paddle must move at 2400 but Pololu 100:1 micro metal gearmotor HP 6V manages 1860")


def test_a_design_stands_free_on_the_floor_and_fails_when_it_would_tip_until_held_down(design: Path) -> None:
    report, _ = run(design)
    assert status(report, "stand") == "pass"
    assert "Its centre of mass stays over the footprint at the sampled positions, one joint at a time." in report.summary

    # A heavy load far out on the shelf pulls its centre of mass off the plate's footprint.
    add_slab(design, "shelf")
    connect(design, "{id: shelf_on_plate, put: shelf, onto: base_plate/face:top, offset_mm: [0, 26, 0], hinge: {at_mm: [0, 30, 6], axis: [1, 0, 0], range_deg: [-90, 0], hold: free, load: {mass_g: 2000, at_mm: [0, -150, 4]}}}")
    report, _ = run(design)
    assert status(report, "stand") == "fail"
    assert detail(report, "stand").startswith("it tips over as built: its centre of mass is 86 mm outside its footprint, on its -Y side")
    assert "Widen the base by about 86 mm toward -Y" in detail(report, "stand")
    assert "low in the middle of the base, or hold it down and say how with `mounted:`" in detail(report, "stand")
    assert not report.ok

    edit(design / "design.yaml", "\nsubsystems:", "\nmounted: two M4 screws into the bench\nsubsystems:")
    report, _ = run(design)
    assert status(report, "stand") == "not_checked"
    assert detail(report, "stand").startswith("held down by two M4 screws into the bench, which is not checked: it needs a real test; without it, it tips over")
    assert "It stays up only because it is held down (two M4 screws into the bench); that is not checked." in report.open
    assert glb(design)["asset"]["extras"]["mounted"] == "two M4 screws into the bench"


def test_mount_requires_a_unique_open_hole_on_the_named_face():
    from types import SimpleNamespace
    from build123d import Cylinder, GeomType, Pos
    from tcad.pipeline import Built, _check_mount
    from tcad.schema import MechanicalMount

    for case in ("valid", "duplicate", "buried", "post", "broken_rim"):
        block = Box(40, 20, 10)
        for x in (-10, 10):
            z = {"buried": -3, "post": 6}.get(case, 0)
            tool = Cylinder(2, 12).moved(Pos(x, 0, z))
            block = block + tool if case == "post" else block - tool
        if case == "broken_rim":
            block -= Box(10, 4, 12).moved(Pos(15, 0, 0))
        model = Model()
        model.part = block
        model.tag("top", next(f for f in block.faces().filter_by(Axis.Z) if f.center().Z == 5))
        model.tag("holes", block.faces().filter_by(GeomType.CYLINDER))
        item = Built(SimpleNamespace(spec=SimpleNamespace(id="plate")), part=block)
        item.entities, _ = model.resolve("plate")
        mount = MechanicalMount(type="mechanical_mount", id="mount", face="top", bolt_pattern={
            "holes": "holes", "hole_diameter_mm": 4,
            "positions_mm": [(-10, 0, 5), (-10 if case == "duplicate" else 10, 0, 5)],
        })
        assert _check_mount(item, mount).status == ("pass" if case == "valid" else "fail"), case


def test_support_tracks_floor_contacts_and_installed_hardware():
    from types import SimpleNamespace
    from build123d import Cylinder, Pos, Sphere
    from tcad.pipeline import Built, Fastener, Joint, _check_stand, _review_envelopes, _roll_up
    from tcad.schema import Budgets

    def piece(name, part):
        spec = SimpleNamespace(id=name, material=SimpleNamespace(density_g_cm3=1))
        return Built(SimpleNamespace(spec=spec), part=part)

    spec = Design(schema="tcad/design@0", id="trial", name="Trial", subsystems=["base", "foot"],
                  budgets=Budgets(envelope_mm=(20, 20, 10)))
    tree = SimpleNamespace(spec=spec, walk=lambda: [])

    def balance(items, joints=()):
        report = Report("trial")
        _check_stand(tree, items, joints, report)
        return report.checks[0]

    assert balance({"base": piece("base", Sphere(10))}).status == "fail"
    # A footprint shared on paper cannot transmit reactions through empty air.
    mirrored = {name: piece(name, Pos(35 * sign, 0, 10) * Box(4, 10, 20)
                                 + Pos(20 * sign, 0, 25) * Box(36, 10, 10))
                for name, sign in (("left", -1), ("right", 1))}
    assert balance(mirrored).status == "fail"
    plates = {"bottom": piece("bottom", Box(40, 20, 8)), "top": piece("top", Box(40, 20, 16))}
    for x, z, expected in ((0, 12, "pass"), (0, 13, "fail"), (16, 12, "pass"), (26, 12, "fail")):
        plates["top"].world = Pos(x, 0, z)
        assert balance(plates).status == expected
    # The block touches the upright only on its side. Friction or another
    # restraint would be needed to explain the support.
    rail = piece("rail", Pos(0, 0, 2) * Box(40, 20, 4) + Pos(19, 0, 14) * Box(2, 20, 20))
    cargo = piece("cargo", Pos(13, 0, 12) * Box(10, 10, 10))
    assert balance({"rail": rail, "cargo": cargo}).status == "not_checked"
    cargo.part = None
    cargo.node.spec.source = "model.py"
    assert balance({"rail": rail, "cargo": cargo}).status == "not_checked"
    base = Box(40, 10, 5).moved(Pos(0, 0, 5.5)) + Box(3, 10, 4).moved(Pos(-17, 0, 2))
    items = {"base": piece("base", base), "foot": piece("foot", Box(3, 10, 3).moved(Pos(17, 0, 1.5)))}
    assert balance(items).status == "pass"
    # A moving foot can keep the assembly upright even when the fixed support alone cannot.
    sliding = Joint("move", "slide", "foot", ["foot"], (0, 0, 0), (1, 0, 0),
                    0, 0.25, 0, None, None, None, [])
    assert balance(items, [sliding]).status == "not_checked"
    for direction in (1, -1):
        joint = Joint("move", "slide", "foot", ["foot"], (0, 0, 0), (0, 0, direction),
                      0, 0.25, 0, None, None, None, [])
        result = balance(items, [joint])
        assert result.status == "fail"
        assert ("below the floor" if direction < 0 else "tips over") in result.detail

    block = piece("base", Box(20, 20, 10))
    state = {}
    initial = Report("trial")
    _roll_up(tree, {"base": block}, initial)
    _review_envelopes(initial, state)
    block.hardware = [Fastener("screw", "M4", "mount", Cylinder(2, 5), Pos(6, 0, -7.5), 1)]
    report = Report("trial")
    assert _roll_up(tree, {"base": block}, report)["envelope_z_mm"] == pytest.approx(15)
    _review_envelopes(report, state)
    assert report.budgets[-1]["status"] == "fail"
    assert "trial Z exceeds its envelope by 5 mm" in report.budgets[-1]["detail"]
    assert "Last fit was 10 mm" in report.budgets[-1]["detail"]
    spec.budgets = Budgets(envelope_mm=(20, 20, 12))
    revised = Report("trial")
    _roll_up(tree, {"base": block}, revised)
    _review_envelopes(revised, state)
    assert "Last fit" not in revised.budgets[-1]["detail"]
    assert balance({"base": block}).status == "fail"


def test_a_loose_stack_must_transfer_its_load_without_an_unconnected_counterweight():
    from types import SimpleNamespace
    from build123d import Pos
    from tcad.pipeline import Built, _check_stand

    shapes = {"base": Pos(0, 0, 1) * Box(6, 10, 2) + Pos(0, 0, 3) * Box(40, 10, 2),
              "block": Box(8, 8, 10), "loose": Pos(50, 0, 1.5) * Box(10, 10, 3)}
    spec = Design(schema="tcad/design@0", id="stack", name="Stack", subsystems=list(shapes))
    items = {}
    for key, shape in shapes.items():
        node = SimpleNamespace(spec=SimpleNamespace(id=key, material=SimpleNamespace(density_g_cm3=1)))
        items[key] = Built(node, part=shape)
    # At 6 mm the stack's center is inside its 3 mm half-foot. At 14 mm
    # the top remains completely on the plate but the whole stack tips.
    for x in (6, 14):
        items["block"].world = Pos(x, 0, 9)
        report = Report("stack")
        _check_stand(SimpleNamespace(spec=spec), items, [], report)
        assert report.checks[0].status == ("pass" if x * 640 / (640 + 920) < 3 else "fail")


def test_paired_joint_collisions_with_clear_individual_sweeps():
    from types import SimpleNamespace
    from build123d import Pos
    from tcad.pipeline import Built, Fastener, Joint, _paired_motion, _sweep

    def cube(key, x, y):
        model = Model()
        model.part = Box(2, 2, 2)
        node = SimpleNamespace(spec=SimpleNamespace(id=key))
        return Built(node, world=Pos(x, y, 0), part=model.part, entities=model.resolve(key)[0])

    def slide(name, axis, moves):
        return Joint(name, "slide", moves[0], moves, (0, 0, 0), axis, 0, 5, 0, None, None, None, [])

    left = slide("left", (1, 0, 0), ["a"])
    right = slide("right", (-1, 0, 0), ["b"])
    built = {"a": cube("a", 0, 0), "b": cube("b", 10, 0)}
    for joint in (left, right):
        assert _sweep(joint, built, {}, {})[0].status == "pass"
    assert _paired_motion(left, right, built).status == "fail"
    built["b"].world = Pos(12, 0, 0)
    assert _paired_motion(left, right, built).status == "pass"
    built["a"].hardware = [Fastener("screw", "M4", "mount", Box(1, 1, 1), Pos(1.5, 0, 0), 1)]
    for joint in (left, right):
        assert _sweep(joint, built, {}, {})[0].status == "pass"
    assert _paired_motion(left, right, built).status == "fail"
    built["a"].hardware.clear()

    # A tool on an XY stage reaches the obstacle only after both slides move.
    built["b"].world = Pos(5, 5, 0)
    built["carriage"] = cube("carriage", 0, -5)
    parent = slide("x", (1, 0, 0), ["carriage", "a"])
    child = slide("y", (0, 1, 0), ["a"])
    for joint in (parent, child):
        assert _sweep(joint, built, {}, {})[0].status == "pass"
    assert _paired_motion(child, parent, built).status == "fail"


def test_missing_leaf_and_incomplete_collision_hull_block_pass(design):
    from tcad.pipeline import _proxy_check, Built
    edit(design / "design.yaml", "  - bracket", "  - bracket\n  - latch")
    (design / "latch").mkdir()
    (design / "latch/subsystem.yaml").write_text("schema: tcad/subsystem@0\nid: latch\nname: Latch\n")
    report, tree = run(design)
    assert status(report, "rebuild:latch") == "not_checked"
    part = Built(tree.by_id()["bracket"], part=Box(10, 10, 10))
    for width, expected in [(10, "pass"), (5, "not_checked")]:
        part.collision_hulls = [[v for vertex in Box(width, 10, 10).vertices() for v in tuple(vertex)]]
        assert _proxy_check(part).status == expected
