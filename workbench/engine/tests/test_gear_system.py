"""Exercise generated sources, the checked report and the actual GLB consumed by playback."""

import json
import math
import struct

import pytest
import yaml

from tcad.cli import main


def _args(folder, kind, load):
    return ["gears", "--kind", kind, "--module-mm", "1", "--face-mm", "4", "--bore-mm", "4",
            "--backlash-mm", "0.1", "--angle-deg", "7", "--rpm", "120", "--efficiency", "0.8",
            "--no-load-rpm", "180", "--stall-n-mm", "10", "--load-n-mm", str(load), "--out", str(folder)]


def _model(folder):
    glb = (folder / "build/model.glb").read_bytes()
    length, kind = struct.unpack_from("<I4s", glb, 12)
    assert kind == b"JSON"
    return json.loads(glb[20:20 + length])


def _build(folder, code):
    assert main(["build", str(folder)]) == code
    report = json.loads((folder / "build/report.json").read_bytes())
    return report, _model(folder)["asset"]["extras"]


def test_planetary_playback_tracks_checked_shafts_and_rejects_an_edited_seat(tmp_path, capsys):
    folder = tmp_path / "planetary"
    args = _args(folder, "planetary", 8) + ["--driver", "24", "--driven", "24", "--planets", "3"]
    assert main(args) == 0
    generated = json.loads(capsys.readouterr().out)
    assert generated["output_rpm"] == pytest.approx(30)
    report, extras = _build(folder, 0)
    assert report["verdict"] == "incomplete"
    assert len(report["gears"]["meshes"]) == 6
    for mesh in report["gears"]["meshes"].values():
        assert mesh["contact"]["status"] == "pass"
        assert mesh["bending"]["status"] == "not_checked"
    preview = extras["gear_train"]
    assert preview["shafts"] == report["gears"]["shafts"]
    assert preview["input_rpm"] == 180
    assert preview["torque_n_mm"] == 10
    assert preview["load_n_mm"] == 8
    assert preview["efficiency"] == 0.8
    assert preview["backlash_deg"] == pytest.approx(generated["output_free_play_deg"])
    shafts = {shaft["id"]: shaft for shaft in preview["shafts"]}
    assert shafts["ring"]["ratio"] == 0
    assert shafts["carrier"]["ratio"] == pytest.approx(0.25)
    for i in range(1, 4):
        planet = shafts[f"planet_{i}"]
        assert planet["carrier_ratio"] == pytest.approx(0.25)
        assert planet["ratio"] == pytest.approx(-0.5)
        assert planet["inertia_kg_m2"] > 0
        assert planet["center_mm"] == pytest.approx(generated["layout"][planet["id"]]["center_mm"])

    # Same ideal pitch centers and tooth counts, but the CAD itself moved axially.
    path = folder / "planet_1/subsystem.yaml"
    spec = yaml.safe_load(path.read_bytes())
    spec["placement"]["translate_mm"][2] += 1
    path.write_text(yaml.safe_dump(spec), encoding="utf8")
    edited, extras = _build(folder, 1)
    assert edited["verdict"] == "failed"
    assert any(c["id"] == "gear_geometry" and c["status"] == "fail" for c in edited["checks"])
    assert "gear_train" not in extras


def test_compound_stall_boundary_and_second_stage_tooth_overload(tmp_path):
    folder = tmp_path / "compound"
    rating = tmp_path / "bending.json"
    # Both stages have the same geometry. Stage two sees twice the input torque.
    data = dict(driver_form_factor=0.25, driven_form_factor=0.4, driver_allowable_mpa=1.5,
                driven_allowable_mpa=10, safety_factor=1, basis="Synthetic test limits")
    rating.write_text(json.dumps({"driver_driven": data, "pinion_output": data}))
    args = _args(folder, "compound", 32) + [
        "--driver", "18", "--driven", "36", "--pinion", "18", "--output", "36", "--bending", str(rating),
    ]
    assert main(args) == 0
    report, _ = _build(folder, 1)
    assert report["verdict"] == "failed"
    checks = {c["id"]: c["status"] for c in report["checks"]}
    assert checks["gear_drive"] == "fail"  # 10 N mm × 4 × 0.8 equals the load, no running margin.
    assert checks["tooth_bending:driver_driven"] == "pass"
    assert checks["tooth_bending:pinion_output"] == "fail"
    second = report["gears"]["meshes"]["pinion_output"]["bending"]
    assert second["basis"] == data["basis"]
    assert second["evidence"]["torque_n_mm"] == pytest.approx(20)
    assert second["evidence"]["driver"]["stress_mpa"] == pytest.approx(20 / 9)


def test_shared_drive_binds_two_rotors_and_screens_initial_load_only(tmp_path):
    from tcad.pipeline import criteria
    from tcad.schema import load_design

    folder = tmp_path / "shared"
    args = _args(folder, "compound", 0) + ["--driver", "18", "--driven", "36", "--pinion", "18", "--output", "36"]
    args[args.index("--backlash-mm") + 1] = "0"
    assert main(args) == 0
    path = folder / "design.yaml"
    design = yaml.safe_load(path.read_bytes())
    for name, x in (("pump", 0), ("mill", 27)):
        rotor = folder / name
        rotor.mkdir()
        design["subsystems"].append(name)
        spec = yaml.safe_load((folder / "pinion/subsystem.yaml").read_bytes())
        spec.update(id=name, placement={"translate_mm": [x, 0, 20]})
        (rotor / "subsystem.yaml").write_text(yaml.safe_dump(spec), encoding="utf8")
        (rotor / "model.py").write_text("""from build123d import Cylinder
from tcad import Model

def build():
    model = Model()
    model.part = Cylinder(5, 4)
    return model
""", encoding="utf8")
    event = dict(at_s=0.125, engaged=True)
    design["gear_train"]["drive"].update(stall_n_mm=3, efficiency=0.1)
    branches = design["gear_train"]["branches"] = [
        dict(shaft="driven", piece="pump", load_n_mm=0.5),
        dict(shaft="output", piece="mill", load_n_mm=0.2, jammed=True, engaged=False, events=[event]),
    ]
    path.write_text(yaml.safe_dump(design), encoding="utf8")
    initial = criteria(load_design(folder))
    report, extras = _build(folder, 0)
    preview = extras["gear_train"]
    assert preview["kind"] == "shared"
    assert preview["branches"] == report["gears"]["branches"]
    pump, mill = preview["branches"]
    assert pump["engaged"] and not pump["jammed"] and pump["events"] == []
    assert mill["events"] == [event] and mill["jammed"] and not mill["engaged"]
    # Cylinder J = m R² / 2, independently in SI at 1240 kg/m³.
    inertia = 1240 * math.pi * 0.005**4 * 0.004 / 2
    for rotor in (pump, mill):
        assert rotor["inertia_kg_m2"] == pytest.approx(inertia, rel=1e-8, abs=0)
    checks = {c["id"]: c["status"] for c in report["checks"]}
    assert checks["gear_drive"] == "pass"
    assert checks["gear_schedule"] == "not_checked"
    assert report["verdict"] == "incomplete"
    event["at_s"] += 0.01
    path.write_text(yaml.safe_dump(design), encoding="utf8")
    assert criteria(load_design(folder)) != initial

    # A 2:1 followed by a second 2:1 reflects 0.5/2 + 0.2/4 = 0.3 N mm.
    # This exactly exhausts 3 N mm at 10% efficiency despite floating-point roundoff.
    branches[1].update(engaged=True, jammed=False, events=[])
    path.write_text(yaml.safe_dump(design), encoding="utf8")
    stalled, _ = _build(folder, 1)
    assert any(c["id"] == "gear_drive" and c["status"] == "fail" for c in stalled["checks"])
    branches[1].update(jammed=True, load_n_mm=0)
    path.write_text(yaml.safe_dump(design), encoding="utf8")
    jammed, _ = _build(folder, 1)
    assert any(c["id"] == "gear_drive" and c["status"] == "fail" and "mill" in c["detail"]
               for c in jammed["checks"])

    mill_path = folder / "mill/subsystem.yaml"
    spec = yaml.safe_load(mill_path.read_bytes())
    spec["placement"]["translate_mm"][0] += 1
    mill_path.write_text(yaml.safe_dump(spec), encoding="utf8")
    offset, extras = _build(folder, 1)
    assert any(c["id"] == "gear_geometry" and "mill" in c["detail"] for c in offset["checks"])
    assert "gear_train" not in extras


def test_shared_contract_rejects_conflicting_load_paths_and_ambiguous_events():
    from tcad.gear_specs import CompoundSpec

    pump = dict(shaft="driven", piece="pump", load_n_mm=12)
    mill = dict(shaft="output", piece="mill", load_n_mm=8)
    drive = dict(no_load_rpm=180, stall_n_mm=10, load_n_mm=0, efficiency=0.8)
    train = dict(kind="compound", driver=18, driven=36, pinion=18, output=36, module_mm=1,
                 face_mm=4, bore_mm=4, backlash_mm=0, drive=drive, branches=[pump, mill])
    CompoundSpec.model_validate(train)
    for change in (
        dict(coupling=dict(joint="arm")), dict(backlash_mm=0.1), dict(drive={**drive, "load_n_mm": 1}),
        dict(branches=[pump]), dict(branches=[pump, {**mill, "piece": "pinion"}]),
        dict(branches=[pump, {**mill, "piece": "pump"}]), dict(branches=[pump, {**mill, "shaft": "driven"}]),
    ):
        with pytest.raises(ValueError):
            CompoundSpec.model_validate({**train, **change})
    for events in (
        [dict(at_s=1)], [dict(at_s=1, engaged=None)], [dict(at_s=1, jammed=1)],
        [dict(at_s=1, load_n_mm=-1)], [dict(at_s=1, jammed=True), dict(at_s=1, jammed=False)],
        [dict(at_s=i + 1, load_n_mm=i) for i in range(65)],
    ):
        with pytest.raises(ValueError):
            CompoundSpec.model_validate({**train, "branches": [pump, {**mill, "events": events}]})


def test_negative_resisting_load_does_not_write_a_design(tmp_path):
    folder = tmp_path / "bad"
    assert main(_args(folder, "pair", -1) + ["--driver", "18", "--driven", "36"]) == 2
    assert not folder.exists()


def test_changed_backlash_without_recutting_the_teeth_blocks_preview(tmp_path):
    folder = tmp_path / "pair"
    assert main(_args(folder, "pair", 5) + ["--driver", "18", "--driven", "36"]) == 0
    path = folder / "design.yaml"
    spec = yaml.safe_load(path.read_bytes())
    spec["gear_train"]["backlash_mm"] = 0.2
    path.write_text(yaml.safe_dump(spec), encoding="utf8")
    report, extras = _build(folder, 1)
    assert any(c["kind"] == "gear_geometry" and "tooth width" in c["detail"] for c in report["checks"])
    assert "gear_train" not in extras


def _copy_example(tmp_path, name):
    import shutil
    from pathlib import Path

    source = Path(__file__).resolve().parents[2] / "examples" / name
    return shutil.copytree(source, tmp_path / name, ignore=shutil.ignore_patterns("build", ".tcad", ".history", "__pycache__"))


def test_slider_crank_exports_only_closed_travel_and_separates_reach_from_pin_fit(tmp_path):
    from tcad.pipeline import criteria
    from tcad.schema import load_design

    folder = _copy_example(tmp_path, "slider_crank")
    report, extras = _build(folder, 0)
    link = criteria(load_design(folder))["shaft linkage to stroke"]
    assert extras["gear_train"]["linkages"] == report["gears"]["linkages"] == [link]
    assert [c["joint"] for c in extras["gear_train"]["couplings"]] == ["crank_turn"]
    checks = {c["id"]: c["status"] for c in report["checks"]}
    assert checks["linkage_reach"] == "pass"
    assert checks["cycle_collision"] == "pass"
    assert report["gears"]["cycle"]["input_turns"] == 2
    assert "input_shaft" not in report["gears"] and "input_shaft" not in extras["gear_train"]
    assert report["gears"]["cycle"]["excluded_meshes"] == [["lay_gear", "motor_gear"]]
    assert checks["motion:stroke"] == checks["motion:crank_turn"] == checks["linkage_fit"] == "not_checked"
    assert report["verdict"] == "incomplete"

    path = folder / "design.yaml"
    raw = yaml.safe_load(path.read_bytes())
    # Excessive stiffness must disable dynamics without erasing the CAD sweep.
    raw["shaft_network"]["input_shaft"] = dict(length_mm=20, outer_diameter_mm=8, inner_diameter_mm=0,
                                               shear_modulus_mpa=80000, failure_shear_mpa=200, motor_inertia_kg_m2=2e-6)
    path.write_text(yaml.safe_dump(raw), encoding="utf8")
    report, extras = _build(folder, 1)
    checks = {c["id"]: c["status"] for c in report["checks"]}
    assert checks["input_shaft"] == "fail"
    assert checks["cycle_collision"] == "pass"
    assert extras["gear_train"] == {"kind": "mechanism_network", "invalid": True}

    # A 14 mm throw needs 28 mm of stroke, regardless of rod length.
    del raw["shaft_network"]["input_shaft"]
    next(c for c in raw["connections"] if c["id"] == "stroke")["slide"]["range_mm"] = [-27.99, 0]
    path.write_text(yaml.safe_dump(raw), encoding="utf8")
    report, extras = _build(folder, 1)
    assert any(c["status"] == "fail" and "needs travel" in c["detail"] for c in report["checks"])
    assert any(c["id"] == "cycle_collision" and c["status"] == "not_checked" for c in report["checks"])
    assert extras["gear_train"] == {"kind": "mechanism_network", "invalid": True}


def test_cycle_catches_rod_interference_between_five_degree_samples(tmp_path):
    from tcad.pipeline import criteria
    from tcad.schema import load_design

    folder = _copy_example(tmp_path, "slider_crank")
    path = folder / "design.yaml"
    design = yaml.safe_load(path.read_bytes())
    design["subsystems"].append("probe")
    motor = dict(idle_current_a=0.1, stall_current_a=2, thermal=dict(
        initial_c=20, ambient_c=20, shutdown_c=30, winding_resistance_ohm=1,
        thermal_capacity_j_per_c=0.2, thermal_resistance_c_per_w=10))
    design["shaft_network"]["motor"] = motor
    shaft = dict(length_mm=50, outer_diameter_mm=2, inner_diameter_mm=1,
                 shear_modulus_mpa=500, failure_shear_mpa=2.4, motor_inertia_kg_m2=2e-6)
    design["shaft_network"]["input_shaft"] = shaft
    path.write_text(yaml.safe_dump(design), encoding="utf8")
    probe = folder / "probe"
    probe.mkdir()
    spec = yaml.safe_load((folder / "plate/subsystem.yaml").read_bytes())
    radius, angle = 19.795, math.radians(117.5)
    spec.update(id="probe", placement={"translate_mm": [radius * math.cos(angle), -radius * math.sin(angle), 18]})
    (probe / "subsystem.yaml").write_text(yaml.safe_dump(spec), encoding="utf8")
    (probe / "model.py").write_text(
        "from tcad import Model\nfrom build123d import Cylinder\n\n"
        "def build():\n    m = Model()\n    m.part = Cylinder(1, 3.9)\n    return m\n", encoding="utf8")

    # The cylindrical rod end and the probe miss at both adjacent grid points.
    def separation(offset):
        return math.hypot(radius - 14 * math.cos(offset), 14 * math.sin(offset))

    assert separation(math.radians(2.5)) > 4.8 + 1
    report, extras = _build(folder, 1)
    assert report["verdict"] == "failed"
    preview = extras["gear_train"]
    targets = criteria(load_design(folder))
    assert preview["motor"] == report["gears"]["motor"] == targets["shaft network motor"] == motor
    assert preview["input_shaft"] == targets["shaft network input shaft"] == shaft
    # Integrate shear stress over a ring with radii 0.5 and 1 mm.
    # Failure strain = outer radius * twist / length.
    polar = 2 * math.pi * (1 - 0.5**4) / 4
    assert report["gears"]["input_shaft"] == pytest.approx({
        **shaft, "stiffness_n_mm_per_rad": 10 * polar, "failure_torque_n_mm": 2.4 * polar,
        "failure_twist_rad": 0.24,
    })
    assert any(c["id"] == "input_shaft" and c["status"] == "not_checked" for c in report["checks"])
    cycle = report["gears"]["cycle"]
    assert cycle["status"] == "fail"
    hit = cycle["collision"]
    assert set(hit["pieces"]) == {"connecting_rod", "probe"}
    # Independent volume from the two circular segments at the reported angle.
    def volume(input_rad):
        d = separation(angle - input_rad / 2)
        x = (d * d + 4.8**2 - 1) / (2 * d)
        area = 4.8**2 * math.acos(x / 4.8) + math.acos(d - x) - d * math.sqrt(4.8**2 - x * x)
        return area * 3.9

    assert hit["overlap_mm3"] == pytest.approx(volume(math.radians(hit["input_deg"])), abs=1e-7)
    assert hit["overlap_mm3"] > 0.001
    stop = preview["obstruction"]
    assert stop == cycle["obstruction"]
    assert stop["pieces"] == hit["pieces"]
    assert stop["period_rad"] == pytest.approx(2 * math.tau)
    assert stop["low_rad"] < math.radians(hit["input_deg"]) < stop["high_rad"]
    # Both boundaries must straddle the volume threshold within 1e-7 rad.
    for edge, sign in ((stop["low_rad"], -1), (stop["high_rad"], 1)):
        assert volume(edge + sign * 1e-7) < 0.001 < volume(edge - sign * 1e-7)


def test_four_bar_checks_second_motor_turn_and_refuses_unresolved_intervals(tmp_path, monkeypatch):
    from build123d import Cylinder, Pos
    from tcad import cycle_check
    from tcad.pipeline import Built, Report
    from tcad.schema import load_design

    tree = load_design(_copy_example(tmp_path, "slider_crank"))
    network = tree.spec.shaft_network
    height = math.sqrt(56**2 - 46**2)
    network.linkages[0].follower_pin_mm = [60, height, 18]
    joints = [
        dict(id="crank_turn", kind="hinge", moves=["arm"], origin_mm=[0, 0, 10.5], axis=[0, 0, 1], range=[-180, 180]),
        dict(id="stroke", kind="hinge", moves=["piston"], origin_mm=[60, 0, 24], axis=[0, 0, 1], range=[-8, 55]),
    ]
    # Isolate the rocker tip and a short fixed obstacle inside its swept cylinder.
    nodes = tree.by_id()
    built = {k: Built(node, part=Cylinder(1, 1), world=Pos(0, 0, -10*i))
             for i, (k, node) in enumerate(nodes.items())}
    built["piston"] = Built(nodes["piston"], part=Cylinder(0.5, 2), world=Pos(60, height, 24))

    def run(x):
        built["plate"] = Built(nodes["plate"], part=Cylinder(0.5, 1), world=Pos(x, 31.853, 24))
        report = Report("rocker", joints=joints, gears={})
        cycle_check.check_cycle(network, built, report)
        return report.gears["cycle"]

    # The tip reaches (62.322, 31.853) at 662 degrees. On the first turn
    # the crank pin stays below the horizontal and the rocker stays at x <= 60.
    collision = run(62.322)["collision"]
    assert set(collision["pieces"]) == {"plate", "piston"}
    assert 360 < collision["input_deg"] < 720
    assert run(64.322)["status"] == "pass"
    monkeypatch.setattr(cycle_check, "_MAX_DISTANCES", 0)
    assert run(62.322)["status"] == "not_checked"


def test_declared_gear_mesh_does_not_hide_a_moving_fastener(tmp_path):
    from build123d import Cylinder, Pos
    from tcad.cycle_check import check_cycle
    from tcad.pipeline import Built, Fastener, Report
    from tcad.schema import load_design

    tree = load_design(_copy_example(tmp_path, "slider_crank"))
    spec = tree.spec.shaft_network
    spec.linkages, spec.couplings = [], []
    nodes = tree.by_id()
    # At rest the screw head is 35 mm from the driven axis. Half a
    # motor turn later it lies wholly inside the driven wheel's flange.
    built = {
        "motor_gear": Built(nodes["motor_gear"], part=Cylinder(9, 2), world=Pos(-27, 0, 0)),
        "lay_gear": Built(nodes["lay_gear"], part=Cylinder(20, 2), world=Pos(0, 0, 2)),
        "input_shaft": Built(nodes["input_shaft"], part=Cylinder(1, 2), world=Pos(-27, 0, -2)),
        "spindle": Built(nodes["spindle"], part=Cylinder(1, 2), world=Pos(0, 0, -2)),
    }
    head = Fastener("screw", "M1", "hub", Cylinder(0.75, 1.9999), Pos(-8, 0, 2), 1)
    built["motor_gear"].hardware.append(head)
    report = Report("drive", gears={})
    check_cycle(spec, built, report)
    hit = report.gears["cycle"]["collision"]
    assert hit["hardware_on"] == ["motor_gear"]
    assert set(hit["pieces"]) == {"motor_gear", "lay_gear"}
    assert hit["overlap_mm3"] == pytest.approx(math.pi * 0.75**2 * 1.9999)


def test_cycle_period_includes_every_branch_and_never_rounds_a_belt_ratio(tmp_path):
    from tcad.cycle_pose import CyclePose
    from tcad.schema import load_design

    network = load_design(_copy_example(tmp_path, "shaft_network")).spec.shaft_network
    network.branches[-1].events = []
    belt = next(e for e in network.edges if e.kind == "belt")
    # The drum repeats every four turns. A 1:3 fan repeats every three.
    belt.driven_diameter_mm = 36
    network.edges.reverse()
    cycle = CyclePose(network, [])
    assert cycle.turns == 12
    assert cycle.at(4 * math.tau)["winch"].orientation.Z == pytest.approx(0, abs=1e-9)
    assert cycle.at(4 * math.tau)["impeller"].orientation.Z == pytest.approx(120)
    belt.driven_diameter_mm = 36.0001
    with pytest.raises(ValueError, match="256 revolutions"):
        CyclePose(network, [])


def test_linkage_rejects_a_second_driver_and_a_reused_rod(tmp_path):
    from pydantic import ValidationError

    from tcad.schema import Design

    raw = yaml.safe_load((_copy_example(tmp_path, "slider_crank") / "design.yaml").read_bytes())
    network = raw["shaft_network"]
    link, = network["linkages"]
    for patch in [
        {"spans": [dict(shaft="crank", length_mm=50, outer_diameter_mm=2, inner_diameter_mm=1,
                        shear_modulus_mpa=500, failure_shear_mpa=80, hub_inertia_kg_m2=1e-6)]},
        {"couplings": [*network["couplings"], dict(shaft="motor", joint="stroke", travel_mm_per_rad=1)]},
        {"linkages": [dict(link, rod=network["shafts"][0]["pieces"][0])]},
        {"linkages": [dict(link, rod="arm")]},
        {"linkages": [dict(link, follower_pin_mm=[70, 0, 19])]},
    ]:
        with pytest.raises(ValidationError):
            Design.model_validate({**raw, "shaft_network": {**network, **patch}})


def test_four_bar_requires_non_tangent_closure_and_signed_rocker_travel():
    from tcad.shaft_network import Linkage, _check_cycle

    crank = {"origin_mm": [0, 0, 0]}
    link = Linkage(crank="crank", follower="rocker", rod="rod",
                   crank_pin_mm=[10, 0, 0], follower_pin_mm=[60, 30, 0])
    # 60 mm centers, 10 mm crank, 30 mm rocker. At the two dead centers
    # the rocker pin is hypot(50,30) +/- 10 mm from the input pivot.
    # Its arc from vertical runs from -2.646 to +36.993 degrees about +Z.
    rocker = dict(kind="hinge", axis=[0, 0, -1], origin_mm=[60, 0, 0], range=[-37, 2.65])
    _check_cycle(link, crank, rocker)
    with pytest.raises(ValueError, match="needs travel"):
        _check_cycle(link, crank, {**rocker, "range": [-37, 2.64]})
    with pytest.raises(ValueError, match="without a singularity"):
        _check_cycle(link.model_copy(update={"follower_pin_mm": [90, 0, 0]}), crank, rocker)


def test_mechanism_network_binds_signed_joints_and_never_counts_a_payload_twice(tmp_path):
    import shutil
    from pathlib import Path
    from tcad.pipeline import criteria
    from tcad.schema import load_design
    from tcad.visual_review import packet_for

    folder = _copy_example(tmp_path, "network_mechanism")
    path = folder / "design.yaml"
    raw = yaml.safe_load(path.read_bytes())
    links = raw["shaft_network"]["couplings"]
    connections = {c["id"]: c for c in raw["connections"]}
    hinge = connections["crank_turn"]["hinge"]
    hinge["axis"] = [0, 0, -1]
    path.write_text(yaml.safe_dump(raw), encoding="utf8")
    before = criteria(load_design(folder))
    report, extras = _build(folder, 0)
    train = extras["gear_train"]
    assert train["kind"] == "mechanism_network"
    assert "travel_control" not in train and "travel_control" not in report["gears"]
    assert train["branches"] == []
    assert train["couplings"] == report["gears"]["couplings"]
    travel = {c["joint"]: c["travel_per_rad"] for c in train["couplings"]}
    assert travel == pytest.approx({"crank_turn": -1, "lift": -0.008 / math.tau})
    # One motor turn gives half a negative screw turn and half a positive crank turn.
    ratios = {s["id"]: s["ratio"] for s in train["shafts"]}
    assert math.tau * travel["lift"] * ratios["elevator"] == pytest.approx(0.004)
    assert travel["crank_turn"] * ratios["crank"] == pytest.approx(-0.5)
    checks = {c["id"]: c["status"] for c in report["checks"]}
    assert checks["gear_drive"] == checks["drive:lift"] == checks["drive:crank_turn"] == "not_checked"
    assert all(j["drive"] is None and "gear_inertia" not in j for j in extras["joints"])
    assert set(next(j["moves"] for j in extras["joints"] if j["id"] == "lift")) == {"carrier", "weight"}
    if (shutil.which("vp") or shutil.which("node")) and (Path(__file__).parents[3] / "packages/workbench-viewer/node_modules/three").exists():
        _, packet = packet_for(load_design(folder), report)
        end = packet["poses"]["simulation-5.png"]["transmission"]
        assert end["stalled"] and end["reaction_at_input"]["cause"] == "limit"
        assert end["input_torque_n_mm"] == pytest.approx(2.2)
        # Three crank turns, with the sign set by the reversed hinge axis.
        assert end["joint_positions"] == {
            "lift": {"position": pytest.approx(24), "unit": "mm"},
            "crank_turn": {"position": pytest.approx(-1080), "unit": "deg"},
        }

    connections["fastened_weight"]["contact"] = True
    slide = next(c for c in links if c["joint"] == "lift")
    slide["travel_mm_per_rad"] = 2
    path.write_text(yaml.safe_dump(raw), encoding="utf8")
    assert criteria(load_design(folder))["shaft coupling to lift"] != before["shaft coupling to lift"]
    _, extras = _build(folder, 0)
    assert next(j["moves"] for j in extras["joints"] if j["id"] == "lift") == ["carrier"]
    assert next(c["travel_per_rad"] for c in extras["gear_train"]["couplings"]
                if c["joint"] == "lift") == 0.002

    hinge["at_mm"][0] += 1
    path.write_text(yaml.safe_dump(raw), encoding="utf8")
    report, extras = _build(folder, 1)
    assert any(c["id"] == "gear_geometry" and c["status"] == "fail" and "coaxial" in c["detail"]
               for c in report["checks"])
    assert extras["gear_train"] == {"kind": "mechanism_network", "invalid": True}


def test_travel_control_exports_the_slide_thresholds_and_preserves_the_objective(tmp_path):
    from tcad.pipeline import _drift, criteria, run
    from tcad.schema import load_design

    folder = _copy_example(tmp_path, "network_mechanism")
    before = criteria(load_design(folder))
    path = folder / "design.yaml"
    raw = yaml.safe_load(path.read_bytes())
    control = dict(joint="lift", endpoint_tolerance_mm=0.25, min_progress_mm=0.2, window_ticks=30)
    raw["shaft_network"]["travel_control"] = control
    path.write_text(yaml.safe_dump(raw), encoding="utf8")
    report, tree = run(folder)
    train = _model(folder)["asset"]["extras"]["gear_train"]
    assert train["travel_control"] == report.gears["travel_control"] == control
    assert report.to_json()["verdict"] == "incomplete"
    checks = {c.id: c.status for c in report.checks}
    assert checks["travel_control"] == checks["gear_drive"] == "not_checked"

    targets = criteria(tree)
    assert targets["shaft network travel control"] == control
    assert _drift(before, targets)[0] == ["shaft network travel control added"]
    assert _drift(targets, before)[0] == ["shaft network travel control removed"]
    tree.spec.shaft_network.travel_control.window_ticks *= 2
    assert _drift(targets, criteria(tree))[0] == ["shaft network travel control changed"]


def test_identical_stops_need_distinct_evidence_for_torque_drag_and_rollback():
    from tcad.travel_repair import diagnose

    control = dict(joint="lift", status="no_progress", position_mm=0, target_mm=24,
                   cutoff=dict(tick=6, input_torque_n_mm=2))
    sample = dict(tick=6, input_rpm=0, position_mm=0, direction=1)
    budget = dict(stall_n_mm=2, forward_n_mm=3, frictionless_n_mm=2.5, reverse_n_mm=-1,
                  slide_sign=1, reverse_frictionless_n_mm=-2)
    reading = dict(travel_control=control, cutoff_motion=sample, input_torque_n_mm=0, breakaway=budget,
                   joint_positions={"lift": dict(position=0, unit="mm")})
    assert diagnose(reading)["diagnosis"] == "insufficient_torque"
    budget["frictionless_n_mm"] = 2
    assert diagnose(reading)["diagnosis"] is None
    budget["frictionless_n_mm"] = 1.5
    assert diagnose(reading)["diagnosis"] == "friction_limited"
    sample["input_rpm"] = 5
    assert diagnose(reading)["diagnosis"] == "slow_progress"
    control["cutoff"]["pieces"] = ["box", "wall"]
    assert diagnose(reading)["diagnosis"] is None
    sample.update(position_mm=24, input_rpm=0)
    control.update(status="lost_hold", position_mm=23.98)
    assert diagnose(reading)["diagnosis"] == "backdrive"
    budget["reverse_n_mm"] = 1
    assert diagnose(reading)["diagnosis"] is None
    sample.update(direction=-1, position_mm=0)
    control["target_mm"] = 0
    reading["joint_positions"]["lift"]["position"] = 1
    budget["forward_n_mm"] = -1
    assert diagnose(reading)["diagnosis"] == "backdrive"
    control["status"] = "feedback_lost"
    assert diagnose(reading)["diagnosis"] is None


def test_repair_evidence_requires_the_actual_pair_and_an_unpowered_reading(tmp_path):
    from tcad.schema import load_design
    from tcad.travel_repair import _arrived, _passed, _support, diagnose

    tree = load_design(_copy_example(tmp_path, "network_mechanism"))
    report = dict(joints=[dict(id="lift", moves=["weight", "carrier"])],
                  checks=[dict(id="motion:lift", status="fail", detail="carrier hits guide at 9.6 mm.")],
                  requirements=[dict(id="REQ-BORE", status="pass")],
                  budgets=[dict(subject="guide", metric="mass_g", status="pass")])
    fault = dict(status="no_progress", cutoff=dict(pieces=["weight", "guide"]))
    with pytest.raises(ValueError, match="contact pair"):
        _support(tree, report, fault)
    assert _passed(report) - _passed(dict(report, requirements=[], budgets=[])) == {
        "requirement:REQ-BORE", "budget:guide:mass_g"}
    frame = dict(input_torque_n_mm=0, joint_positions={"lift": dict(position=24, unit="mm")},
                 travel_control=dict(joint="lift", position_mm=24, target_mm=24,
                                     status="arrived", cutoff=dict(seconds=4)))
    assert not _arrived(frame, 24, 0.01, 4)
    assert _arrived(frame, 24, 0.01, 4 + 1 / 60)
    for status in ("lost_hold", "feedback_lost", "no_progress"):
        frame["travel_control"]["status"] = status
        assert not _arrived(frame, 24, 0.01, 5)
        assert "check-repair" not in diagnose(frame)["detail"]


def test_check_repair_replays_both_strokes_and_keeps_the_engineering_verdict(tmp_path, capsys, monkeypatch):
    import shutil
    from pathlib import Path
    from tcad.schema import load_design
    from tcad.travel_repair import _read, _same_job

    if not ((shutil.which("vp") or shutil.which("node"))
            and (Path(__file__).parents[3] / "packages/workbench-viewer/node_modules/three").exists()):
        pytest.skip("Requires the viewer worker")
    monkeypatch.delenv("TCAD_VISION_COMMAND", raising=False)
    original = _copy_example(tmp_path, "network_mechanism")
    path = original / "design.yaml"
    raw = yaml.safe_load(path.read_bytes())
    raw["shaft_network"]["travel_control"] = dict(joint="lift", endpoint_tolerance_mm=0.01,
                                                    min_progress_mm=0.1, window_ticks=6)
    path.write_text(yaml.safe_dump(raw), encoding="utf8")
    candidate = shutil.copytree(original, tmp_path / "corrected")
    guide = original / "guide/model.py"
    text = guide.read_text(encoding="utf8")
    # The top web underside is at 40.5 mm. The weight starts at 31 mm.
    text = text.replace("return [", "return [Pos(-4.5, 0, 19.5) * Box(6, 27, 6),")
    text = text.replace("a, b, base", "web, a, b, base").replace("model.part = base", "model.part = web + base")
    guide.write_text(text, encoding="utf8")
    assert main(["build", str(original), "--json"]) == 1
    visual = json.loads(capsys.readouterr().out)["visual_review"]
    fault = visual["travel"]
    assert fault["status"] == "no_progress"
    assert fault["position_mm"] == pytest.approx(9.5, abs=0.01)
    assert fault["cutoff"]["pieces"] == ["weight", "guide"]
    assert fault["cutoff"]["input_torque_n_mm"] == pytest.approx(2.2)
    assert fault["input_torque_n_mm"] == 0
    assert main(["build", str(candidate), "--no-visual"]) == 0
    capsys.readouterr()
    command = ["check-repair", str(original), str(candidate)]
    assert main(command) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["recovered"] and result["support"] == "guide"
    assert not result["engineering_verification"] and result["verdict"] == "incomplete"
    for phase, mm in [("outward", 24), ("reverse", 0)]:
        travel = result[phase]
        assert travel["status"] == "arrived" and travel["input_torque_n_mm"] == 0
        assert travel["position_mm"] == pytest.approx(mm, abs=0.01)
        assert travel["joint_positions"]["crank_turn"]["position"] == pytest.approx(mm * 45, abs=0.45)

    # A material edit can leave the objectives intact. Reject it even if the
    # reports have matching targets, and refuse stale GLBs on the CLI.
    before, after = _read(original), _read(candidate)
    payload = candidate / "weight/subsystem.yaml"
    payload.write_text(payload.read_text().replace("7.85", "2.70"), encoding="utf8")
    with pytest.raises(ValueError, match="Only guide/model.py"):
        _same_job(before, (load_design(candidate), after[1]), "guide")
    assert main(command) == 2
    assert "Rebuild" in capsys.readouterr().err


def test_travel_control_requires_a_direct_slide_and_reachable_thresholds(tmp_path):
    from pydantic import ValidationError
    from tcad.schema import Design

    control = dict(joint="lift", endpoint_tolerance_mm=0.25, min_progress_mm=0.2, window_ticks=30)
    for example, joint in [("shaft_network", "lift"), ("slider_crank", "stroke")]:
        raw = yaml.safe_load((_copy_example(tmp_path, example) / "design.yaml").read_bytes())
        raw["shaft_network"]["travel_control"] = dict(control, joint=joint)
        with pytest.raises(ValidationError, match="directly coupled slide"):
            Design.model_validate(raw)

    raw = yaml.safe_load((_copy_example(tmp_path, "network_mechanism") / "design.yaml").read_bytes())
    for invalid in [
        None, dict(control, joint="crank_turn"), dict(control, joint="missing"),
        dict(control, endpoint_tolerance_mm=12), dict(control, min_progress_mm=23.5),
        dict(control, endpoint_tolerance_mm=0), dict(control, min_progress_mm=math.inf),
        dict(control, window_ticks=30.0), dict(control, window_ticks=True), dict(control, window_ticks=3601),
        dict(control, target_mm=24), {"joint": "lift"},
    ]:
        raw["shaft_network"]["travel_control"] = invalid
        with pytest.raises(ValidationError):
            Design.model_validate(raw)
    raw["shaft_network"]["travel_control"] = control
    servo = dict(version=1, box="plate", joint="lift", ticks=60,
                 states=[dict(target=24, when="after_ticks", value=60, next=0)])
    with pytest.raises(ValidationError, match="without other simulation inputs"):
        Design.model_validate({**raw, "simulation_controllers": [servo]})
    lift = next(c for c in raw["connections"] if c["id"] == "lift")
    lift["slide"]["range_mm"] = [-1e308, 1e308]
    with pytest.raises(ValidationError, match="finite slide stroke"):
        Design.model_validate(raw)


def test_mechanism_network_rejects_ambiguous_or_partial_drive_commands(tmp_path):
    from pydantic import ValidationError
    from tcad.schema import Design

    folder = _copy_example(tmp_path, "network_mechanism")
    raw = yaml.safe_load((folder / "design.yaml").read_bytes())
    network = raw["shaft_network"]
    slide = next(c for c in network["couplings"] if c["joint"] == "lift")
    hinge = next(c for c in network["couplings"] if c["joint"] == "crank_turn")
    for links in [
        [slide], [slide, hinge, hinge], [slide, {**hinge, "shaft": "unknown"}],
        [slide, {**hinge, "travel_mm_per_rad": 2}],
        [{**slide, "travel_mm_per_rad": 0}, hinge], [dict(joint="lift", shaft="elevator"), hinge],
    ]:
        with pytest.raises(ValidationError):
            Design.model_validate({**raw, "shaft_network": {**network, "couplings": links}})
    for patch in [{"mounted": None}, {"mounted": " "}, {"simulation_floor_restitution": 0}]:
        with pytest.raises(ValidationError):
            Design.model_validate({**raw, **patch})
    payload = next(c for c in raw["connections"] if c["id"] == "fastened_weight")
    payload.update(contact=True, onto="motor_pulley/face:top")
    with pytest.raises(ValidationError, match="Loose payloads"):
        Design.model_validate(raw)
    payload.update(contact=False, onto="carrier/face:deck")
    lift = next(c for c in raw["connections"] if c["id"] == "lift")
    lift["slide"]["hold"] = "locking pin"
    with pytest.raises(ValidationError):
        Design.model_validate(raw)


def test_network_shares_intermediate_shaft_and_rejects_unmatched_sprockets(tmp_path):
    import shutil
    from pathlib import Path
    from tcad.pipeline import criteria
    from tcad.schema import load_design
    from tcad.visual_review import packet_for

    folder = _copy_example(tmp_path, "shaft_network")
    path = folder / "design.yaml"
    raw = yaml.safe_load(path.read_bytes())
    network = raw["shaft_network"]
    # The belt and first reduction each demand 9/2/.9 = 5 N mm. The drum
    # consumes 32.4/4/.9² = 10 N mm through two edges, not 9 through one.
    network["edges"].reverse()
    network["shafts"].reverse()
    network["drive"]["stall_n_mm"] = 20.1
    path.write_text(yaml.safe_dump(raw), encoding="utf8")
    before = criteria(load_design(folder))
    report, extras = _build(folder, 0)
    assert report["verdict"] == "incomplete"
    train = extras["gear_train"]
    assert train["kind"] == "network"
    if (shutil.which("vp") or shutil.which("node")) and (Path(__file__).parents[3] / "packages/workbench-viewer/node_modules/three").exists():
        _, packet = packet_for(load_design(folder), report)
        assert packet["inspection_command"]["events"][-1]["at_s"] == 5
        first, last = (packet["poses"][f"simulation-{i}.png"] for i in (1, 5))
        assert first["transmission"]["shaft_rpm"]["motor"] > 0
        assert last["seconds"] == 6
        assert last["transmission"]["branches"]["drum"]["engaged"]
    assert "spans" not in train
    assert train["shafts"][0]["id"] == "motor"
    assert {s["id"]: s["ratio"] for s in train["shafts"]} == {
        "motor": 1, "layshaft": -0.5, "fan": 0.5, "drum": -0.25,
    }
    assert train["edges"] == network["edges"]
    assert train["branches"] == report["gears"]["branches"]
    checks = {c["id"]: c["status"] for c in report["checks"]}
    assert checks["gear_drive"] == "pass"
    assert checks["gear_schedule"] == checks["network_load"] == "not_checked"
    assert checks["cycle_collision"] == "not_checked"  # Clutch changes interrupt the common cycle.

    network["drive"]["stall_n_mm"] = 20
    path.write_text(yaml.safe_dump(raw), encoding="utf8")
    assert criteria(load_design(folder)) != before
    report, _ = _build(folder, 1)
    assert any(c["id"] == "gear_drive" and c["status"] == "fail" for c in report["checks"])

    # The pulley flange OD is 13 mm but the pitch diameter is only 12 mm.
    for kind, key, part in [("chain", "driver_teeth", "sprocket"), ("belt", "driver_diameter_mm", "pulley")]:
        edge = next(e for e in network["edges"] if e["kind"] == kind)
        edge[key] += 1
        path.write_text(yaml.safe_dump(raw), encoding="utf8")
        report, extras = _build(folder, 1)
        assert any(c["id"] == "gear_geometry" and c["status"] == "fail" and part in c["detail"]
                   for c in report["checks"])
        assert "gear_train" not in extras
        edge[key] -= 1


def test_flexible_network_splits_cad_inertia_and_checks_unloaded_dynamics(tmp_path):
    from tcad.pipeline import Report, criteria
    from tcad.schema import load_design
    from tcad.shaft_network import bind_input_shaft

    folder = _copy_example(tmp_path, "shaft_network")
    path = folder / "design.yaml"
    raw = yaml.safe_load(path.read_bytes())
    network = raw["shaft_network"]
    del network["branches"][-1]["events"]  # Otherwise the schedule alone precludes a cycle.
    section = dict(length_mm=50, outer_diameter_mm=2, inner_diameter_mm=1,
                   shear_modulus_mpa=500, failure_shear_mpa=80)
    fatigue = dict(reference_amplitude_mpa=10, reference_cycles=1000, exponent=3)
    network["input_shaft"] = dict(section, motor_inertia_kg_m2=2e-6, shear_viscosity_mpa_s=0, fatigue=fatigue)
    network["spans"] = [dict(section, shaft=name, hub_inertia_kg_m2=1e-6) for name in ("drum", "layshaft")]
    network["spans"][0].update(shear_viscosity_mpa_s=0.3, fatigue=fatigue)
    path.write_text(yaml.safe_dump(raw), encoding="utf8")
    report, extras = _build(folder, 0)
    train = extras["gear_train"]
    assert train["input_shaft"] == network["input_shaft"]
    assert "obstruction" not in train
    assert report["gears"]["cycle"]["status"] == "not_checked"
    design = load_design(folder)
    targets = criteria(design)
    assert targets["shaft network input shaft"] == network["input_shaft"]
    assert report["gears"]["input_shaft"]["damping_n_mm_s_per_rad"] == 0
    drum, lay = report["gears"]["spans"]
    polar = math.pi * (2 ** 4 - 1 ** 4) / 32
    assert drum["damping_n_mm_s_per_rad"] == pytest.approx(0.3 * polar / 50)
    assert drum["fatigue"] == report["gears"]["input_shaft"]["fatigue"] == fatigue
    assert {"shear_viscosity_mpa_s", "damping_n_mm_s_per_rad", "fatigue"}.isdisjoint(lay)
    checks = {c["id"]: c["status"] for c in report["checks"]}
    assert checks["input_shaft"] == checks["shaft_span:drum"] == "not_checked"
    inertia = {node["name"]: node["extras"]["inertia_g_mm2"][2][2] * 1e-9
               for node in _model(folder)["nodes"] if "inertia_g_mm2" in node.get("extras", {})}
    shafts = {s["id"]: s for s in train["shafts"]}
    for span, wheel in zip(network["spans"], ("drum_sprocket", "lay_gear"), strict=True):
        name = span["shaft"]
        assert targets[f"shaft span on {name}"] == span
        assert {**span, "driven_inertia_kg_m2": inertia[wheel]} in train["spans"]
        assert shafts[name]["inertia_kg_m2"] == sum(inertia[p] for p in shafts[name]["pieces"])

    # With the winch disconnected, only the hub remains beyond the drum sprocket.
    # Both the damping and inertia reflect by the same squared speed ratio.
    gain = network["drive"]["efficiency"] ** 2
    limit = 245760 / 20 * gain ** 2 * drum["hub_inertia_kg_m2"] * 1000
    spec = design.spec.shaft_network
    for factor, invalid in [(0.99, False), (1.01, True)]:
        spec.spans[0].shear_viscosity_mpa_s = factor * limit * 50 / polar
        drum.update(spec.spans[0].torsion())
        result = bind_input_shaft(spec, train, Report("torsion", gears=report["gears"]))
        assert result.get("invalid", False) is invalid

    # Counting the sprocket twice would hide this unresolved natural frequency.
    del network["input_shaft"]
    del network["spans"][0]["shear_viscosity_mpa_s"]
    network["spans"][0]["hub_inertia_kg_m2"] = 1e-12
    path.write_text(yaml.safe_dump(raw), encoding="utf8")
    report, extras = _build(folder, 1)
    checks = {c["id"]: c["status"] for c in report["checks"]}
    assert checks["gear_geometry"] == checks["gear_drive"] == "pass"
    assert checks["shaft_spans"] == "fail"
    assert checks["cycle_collision"] == "not_checked"
    assert extras["gear_train"] == {"kind": "network", "invalid": True}


def test_input_shaft_must_transmit_the_initial_load_before_the_drive_can_move(tmp_path):
    from tcad.pipeline import Report
    from tcad.schema import load_design
    from tcad.shaft_network import InputShaft, bind_input_shaft

    network = load_design(_copy_example(tmp_path, "shaft_network")).spec.shaft_network
    network.branches[-1].events = []
    # Initial loads reflect 5 + 5 + 10 N mm through the three paths.
    # A solid shaft of radius 1 mm has a polar section modulus of pi/2 mm³.
    def check(limit, viscosity=0, invalid=False):
        network.input_shaft = InputShaft(length_mm=50, outer_diameter_mm=2, inner_diameter_mm=0,
                                         shear_modulus_mpa=500, failure_shear_mpa=2 * limit / math.pi,
                                         motor_inertia_kg_m2=2e-6, shear_viscosity_mpa_s=viscosity)
        report = Report("torsion", gears={})
        preview = dict(kind="network", shafts=[dict(inertia_kg_m2=1e-5, ratio=1)], input_rpm=120, torque_n_mm=30)
        result = bind_input_shaft(network, preview, report)
        if invalid:
            assert result == {"kind": "network", "invalid": True}
        else:
            assert result["input_shaft"] == network.input_shaft.model_dump()
        check, = report.checks
        return check.status

    assert check(19.9) == "fail"
    assert check(20) == "fail"
    assert check(20.1) == "not_checked"
    network.branches[-1].engaged = False
    assert check(19.9) == "not_checked"

    # The damping bound uses relative motion, so both rotor and load inertia matter.
    viscosity = 245760 / (10 * (1 / 2e-6 + 1 / 1e-5)) * 1000 * 50 / (math.pi / 2)
    assert check(19.9, 0.99 * viscosity) == "not_checked"
    assert check(19.9, 1.01 * viscosity, invalid=True) == "fail"


def test_network_rejects_ambiguous_power_paths(tmp_path):
    from pydantic import ValidationError
    from tcad.schema import Design

    folder = _copy_example(tmp_path, "shaft_network")
    raw = yaml.safe_load((folder / "design.yaml").read_bytes())
    network = raw["shaft_network"]
    gear, belt, chain = network["edges"]
    span = dict(shaft="layshaft", length_mm=50, outer_diameter_mm=2, inner_diameter_mm=1,
                shear_modulus_mpa=500, failure_shear_mpa=80, hub_inertia_kg_m2=1e-6)
    fatigue = dict(reference_amplitude_mpa=10, reference_cycles=1000, exponent=3)
    for patch in [
        {"spans": []}, {"spans": [span, span]}, {"spans": [dict(span, shaft="motor")]},
        {"spans": [dict(span, shaft="unknown")]}, {"spans": [dict(span, inner_diameter_mm=2)]},
        {"spans": [dict(span, hub_inertia_kg_m2=0)]}, {"spans": [dict(span, driven_inertia_kg_m2=1)]},
        {"spans": [dict(span, shear_viscosity_mpa_s=None)]}, {"spans": [dict(span, shear_viscosity_mpa_s=-1)]},
        {"spans": [dict(span, fatigue=None)]}, {"spans": [dict(span, fatigue=dict(fatigue, reference_amplitude_mpa=80))]},
        {"spans": [dict(span, fatigue=dict(fatigue, reference_cycles=0.5))]},
        {"spans": [dict(span, fatigue=dict(fatigue, exponent=math.inf))]},
        {"spans": [dict(span, fatigue=dict(fatigue, exponent=1000))]},
        {"spans": [span], "edges": [gear, belt, dict(chain, driver=gear["driven"])]},
    ]:
        with pytest.raises(ValidationError):
            Design.model_validate({**raw, "shaft_network": {**network, **patch}})
    for edges in [
        [gear, belt], [gear, belt, chain, chain],
        [gear, belt, {**chain, "driver": "motor_gear"}],
        [gear, belt, {**chain, "path_piece": "belt"}],
        [gear, belt, {**chain, "path_piece": "winch"}],
        # Each non-input has one predecessor, but two only reach each other.
        [{**chain, "source": "drum", "target": "layshaft", "driver": "drum_sprocket",
          "driven": "lay_sprocket"}, belt, chain],
    ]:
        with pytest.raises(ValidationError):
            Design.model_validate({**raw, "shaft_network": {**network, "edges": edges}})
    with pytest.raises(ValidationError):
        Design.model_validate({**raw, "simulation_floor_restitution": 0})


@pytest.mark.parametrize("name,travel,effort,speed", [
    ("geared_arm", 1, 54, 360),
    ("geared_wheel", 1, 54, 360),
    ("geared_rack", 0.018, 3, 36 * 3.141592653589793),
])
def test_mechanism_drive_is_derived_from_gear_geometry(tmp_path, name, travel, effort, speed):
    report, extras = _build(_copy_example(tmp_path, name), 0)
    assert report["verdict"] == "incomplete"
    joint, = extras["joints"]
    train = extras["gear_train"]
    assert train["coupling"]["joint"] == joint["id"]
    assert train["coupling"]["travel_per_rad"] == (-travel if name == "geared_rack" else travel)
    assert joint["effort"] == pytest.approx(effort)
    assert joint["speed"] == pytest.approx(speed)
    pinion, wheel = train["shafts"]
    inertia = 4 * pinion["inertia_kg_m2"] + wheel["inertia_kg_m2"]
    moving = train["coupling"].get("translating_mass_kg", 0)
    if name == "geared_rack":
        assert moving > 0 and train["coupling"]["fixed_rack"]
        assert "rack" not in joint["moves"]
        assert train["coupling"]["rack_verified"] is True
        assert set(joint["moves"]) == {"carriage", "pinion_bolt", "wheel_bolt"}
        evidence = report["gears"]["rack"]
        assert evidence["axle_engagement_mm"] == pytest.approx({"pinion": 4.6, "wheel": 4.6})
        assert {(s["position_mm"], s["offset_mm"]) for s in evidence["samples"]} == {
            (x, offset) for x in (-14, 0, 14) for offset in (-0.05, 0.05)
        }
        assert all(max(s["wheel_rack_gap_mm"], s["pinion_wheel_gap_mm"]) < 1e-5 for s in evidence["samples"])
    assert joint["gear_inertia"] == pytest.approx(inertia / travel ** 2 + moving)
    assert joint["backlash"] == pytest.approx(0.2 if travel != 1 else train["backlash_deg"])


def test_recessed_head_does_not_prove_axle_reaches_through_gear(tmp_path):
    folder = _copy_example(tmp_path, "geared_rack")
    bolt = folder / "wheel_bolt/model.py"
    bolt.write_text(bolt.read_text().replace('screw("M5", 16)', 'screw("M5", 12)'))
    report, extras = _build(folder, 1)
    assert next(c for c in report["checks"] if c["id"] == "connection:wheel_axle")["status"] == "pass"
    assert any("wheel bore by only 0.6 mm" in c["detail"] for c in report["checks"])
    assert "gear_train" not in extras
    assert extras["joints"][0]["drive"] is None


def test_offset_output_axis_disables_drive(tmp_path):
    folder = _copy_example(tmp_path, "geared_arm")
    path = folder / "design.yaml"
    data = yaml.safe_load(path.read_bytes())
    data["connections"][-1]["hinge"]["at_mm"][0] = 0.1
    path.write_text(yaml.safe_dump(data), encoding="utf8")
    report, extras = _build(folder, 1)
    assert any("coaxial" in c["detail"] for c in report["checks"])
    assert "gear_train" not in extras
    assert extras["joints"][0]["drive"] is None


def test_coupling_rejects_double_load_and_conflicting_drive(tmp_path):
    from tcad.schema import Design

    path = _copy_example(tmp_path, "geared_rack") / "design.yaml"
    data = yaml.safe_load(path.read_bytes())
    train = data["gear_train"]
    train["drive"]["load_n_mm"] = 2
    with pytest.raises(ValueError, match="joint supplies the load"):
        Design.model_validate(data)
    train["drive"]["load_n_mm"] = 0
    data["connections"][-1]["slide"]["drive"] = {"name": "second motor"}
    with pytest.raises(ValueError, match="another drive"):
        Design.model_validate(data)
