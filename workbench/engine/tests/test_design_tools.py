import json
import shutil
from pathlib import Path

import pytest

from tcad.design_tools import design_schema, inspect_design

ARM = Path(__file__).parents[2] / "examples" / "robot_arm"


def test_inspection_reads_yaml_without_executing_or_creating_a_build(tmp_path):
    root = shutil.copytree(ARM, tmp_path / "arm", ignore=shutil.ignore_patterns("build", ".history", "__pycache__"))
    (root / "forearm/model.py").write_text("raise RuntimeError('geometry executed')", encoding="utf-8")
    report = inspect_design(root)
    assert not (root / "build").exists()
    assert report["last_build"]["report_status"] == "missing"
    assert report["calibration"]["engineering_verification"] is False
    records = {r["domain"]: r for r in report["calibration"]["records"]}
    assert set(records) == {"drive", "contact"}
    assert "shoulder" in records["drive"]["applies_to"]
    assert records["contact"]["loose_contact"] == []
    design = report["design"]
    assert design["id"] == "robot_arm"
    assert design["requirements"][2]["min"] == 40
    assert design["connections"][1]["hinge"]["drive"]["torque_n_mm"] == 59
    forearm = next(s for s in report["subsystems"] if s["id"] == "forearm")
    assert forearm["material"]["name"] == "PLA"
    assert forearm["source"] == "model.py"
    for kind in ("design", "subsystem"):
        assert design_schema(kind)["properties"]["schema"]["const"] == f"tcad/{kind}@0"
    json.dumps(report, allow_nan=False)

    build = root / "build"
    build.mkdir()
    prior = build / "report.json"
    prior.write_text(json.dumps({"design": "robot_arm", "ok": False}), encoding="utf-8")
    result = inspect_design(root)
    assert result["last_build"]["historical_only"] is True
    assert result["last_build"]["reported_verdict"] == "failed"
    assert result["engineering_verification"] is False
    prior.write_text('{"design":"elsewhere","verdict":"passed"}', encoding="utf-8")
    assert inspect_design(root)["last_build"]["report_status"] == "different_design"
    prior.write_text("{", encoding="utf-8")
    assert inspect_design(root)["last_build"]["report_status"] == "unreadable"


def test_invalid_design_cannot_be_masked_by_an_old_report(tmp_path):
    (tmp_path / "design.yaml").write_text("schema: [", encoding="utf-8")
    (tmp_path / "build").mkdir()
    (tmp_path / "build/report.json").write_text('{"verdict":"passed"}', encoding="utf-8")
    with pytest.raises(ValueError, match="not valid YAML"):
        inspect_design(tmp_path)


def test_validate_reports_both_plate_material_repairs_before_build(tmp_path, capsys):
    from tcad.cli import main

    (tmp_path / "design.yaml").write_text(
        "schema: tcad/design@0\nid: clamp\nname: Clamp\npurpose: Join plates\nsubsystems: [base, top]\n",
        encoding="utf-8")
    for piece, method in (("base", "printed"), ("top", "3d_printed")):
        folder = tmp_path / piece
        folder.mkdir()
        (folder / "model.py").write_text("raise RuntimeError('geometry executed')", encoding="utf-8")
        (folder / "subsystem.yaml").write_text(
            f"schema: tcad/subsystem@0\nid: {piece}\nname: Plate\npurpose: Clamp\nsource: model.py\n"
            f"material: {{name: PLA, density_g_cm3: 1.24, made: {method}}}\n", encoding="utf-8")

    assert main(["validate", str(tmp_path)]) == 2
    error = capsys.readouterr().err
    assert error.count("made: print") == 2
    for piece in ("base", "top"):
        manifest = tmp_path / piece / "subsystem.yaml"
        assert str(manifest) in error
        manifest.write_text(manifest.read_text().split("made:")[0] + "made: print}", encoding="utf-8")
    assert main(["validate", str(tmp_path)]) == 0
    assert not (tmp_path / "build/report.json").exists()


@pytest.mark.parametrize("command", ["build", "validate"])
def test_invalid_design_reports_geometry_syntax_without_execution(tmp_path, capsys, command):
    from tcad.cli import main

    (tmp_path / "design.yaml").write_text(
        """schema: tcad/design@0
id: sliding_gate
name: Sliding gate
purpose: Dispense through a gate.
subsystems: [base, slider, absent, ../outside]
requirements:
  - id: REQ-BORE
    statement: Vertical through hole
    metric: bore_error_mm
    max: 0.01
    bore: {piece: base, tag: bore, center_mm: [0, 0, 1.5], diameter_mm: 12, depth_mm: 3, min_floor_mm: 0}
  - {id: SIZE, statement: Closed size, metric: envelope_mm, max: [76, 60, 28]}
  - {id: SPACE, statement: Inside space, metric: clear_space_mm, min: [48, 28, 14]}
""", encoding="utf-8")
    for name in ("base", "slider", "build", "other"):
        (tmp_path / name).mkdir()
        (tmp_path / name / "model.py").write_text("# geometry\nif :\n", encoding="utf-8")
    marker = tmp_path / "executed"
    (tmp_path / "helper.py").write_text(f"from pathlib import Path\nPath({str(marker)!r}).touch()", encoding="utf-8")
    (tmp_path / "large.py").write_bytes(b"!" * (256 * 1024 + 1))

    assert main([command, str(tmp_path)]) == 2
    error = capsys.readouterr().err
    assert "requirements.0.bore.min_floor_mm" in error and "through-hole" in error
    assert "gate_error_mm3" in error
    assert "budgets.envelope_mm" in error and "envelope_x_mm" in error
    assert "insertion_overlap_mm3" in error and "insertion.size_mm" in error
    assert all(f"{piece}/subsystem.yaml" in error for piece in ("base", "slider", "absent"))
    assert "outside/subsystem.yaml" not in error
    assert "base/model.py:2:" in error and "slider/model.py:2:" in error
    assert "build/model.py" not in error and "other/model.py" not in error
    assert "large.py: syntax scan skipped" in error
    assert not marker.exists()


def test_shaft_measurements_follow_the_shaft_when_equal_values_change_order(tmp_path):
    import yaml
    from tcad.calibration_evidence import input_ledger
    from tcad.schema import load_design, SchemaError

    root = shutil.copytree(ARM.parent / "shaft_network", tmp_path / "shafts",
                           ignore=shutil.ignore_patterns("build", ".history", ".tcad"))
    path = root / "design.yaml"
    design = yaml.safe_load(path.read_bytes())
    spans = [dict(shaft=name, length_mm=50, inner_diameter_mm=0, outer_diameter_mm=2,
                  shear_modulus_mpa=500, failure_shear_mpa=80, shear_viscosity_mpa_s=2,
                  hub_inertia_kg_m2=1e-6) for name in ("fan", "drum")]
    design["shaft_network"]["spans"] = spans
    key = "design.shaft_network.spans.fan.shear_viscosity_mpa_s"
    source = dict(value=2, basis="measured", reference="fan coupon")
    design["physical_sources"] = {key: source}
    for _ in range(2):
        path.write_text(yaml.safe_dump(design))
        ledger = input_ledger(load_design(root))
        assert ledger[key]["reference"] == "fan coupon"
        assert ledger[key]["unit"] == "mpa_s"
        assert ledger[key.replace("shear_viscosity_mpa_s", "hub_inertia_kg_m2")]["unit"] == "kg_m2"
        assert ledger[key.replace(".fan.", ".drum.")]["basis"] == "declared"
        spans.reverse()
    design["physical_sources"] = {key.replace(".fan.", ".0."): source}
    path.write_text(yaml.safe_dump(design))
    with pytest.raises(SchemaError, match="physical_sources"):
        load_design(root)


def test_controller_and_power_sources_follow_the_joint(tmp_path):
    import yaml
    from tcad.calibration_evidence import input_ledger
    from tcad.schema import load_design, SchemaError

    root = shutil.copytree(ARM.parent / "hinged_box", tmp_path / "box",
                           ignore=shutil.ignore_patterns("build", ".history", ".tcad"))
    path = root / "design.yaml"
    design = yaml.safe_load(path.read_bytes())
    design["connections"][1]["slide"]["drive"] = dict(name="ram", force_n=2, speed_mm_s=50)
    joints = ("drawer_in_box", "lid_on_box")
    controllers = [dict(box="box", version=1, joint=j, ticks=120,
                        states=[dict(target=20, when="after_ticks", value=10, next=0)]) for j in joints]
    actuators = [dict(joint=j, idle_current_a=0.1, stall_current_a=1) for j in joints]
    design["simulation_controllers"] = controllers
    design["simulation_power"] = dict(max_current_a=2, actuators=actuators)
    sources = {
        "design.simulation_controllers.drawer_in_box.ticks": dict(value=120, basis="specified", reference="drawer program"),
        "design.simulation_power.actuators.drawer_in_box.stall_current_a": dict(value=1, basis="measured", reference="ram test"),
    }
    design["physical_sources"] = sources
    for _ in range(2):
        path.write_text(yaml.safe_dump(design))
        ledger = input_ledger(load_design(root))
        for key, source in sources.items():
            assert ledger[key]["reference"] == source["reference"]
            assert ledger[key.replace("drawer_in_box", "lid_on_box")]["basis"] == "declared"
        controllers.reverse()
        actuators.reverse()
    for key, source in sources.items():
        design["physical_sources"] = {key.replace(".drawer_in_box.", ".0."): source}
        path.write_text(yaml.safe_dump(design))
        with pytest.raises(SchemaError, match="physical_sources"):
            load_design(root)


def test_only_unmodified_catalog_ratings_supply_drive_evidence(tmp_path):
    import yaml
    from tcad.calibration_evidence import approval_gaps, input_ledger
    from tcad.cli import PARTS_DIR
    from tcad.schema import load_design

    root = shutil.copytree(ARM, tmp_path / "arm", ignore=shutil.ignore_patterns("build", ".history"))
    shutil.copytree(PARTS_DIR / "servo/sg90", root / "sg90")
    path = root / "design.yaml"
    design = yaml.safe_load(path.read_bytes())
    design["subsystems"].append("sg90")
    design["connections"][1]["hinge"]["drive"] = dict(part="sg90")
    path.write_text(yaml.safe_dump(design))
    manifest = root / "sg90/subsystem.yaml"
    servo = yaml.safe_load(manifest.read_bytes())
    stock = servo["bought"]
    key = "design.connections.shoulder.hinge.drive.torque_n_mm"
    motion = [{"scenario": {"piece": "cup"}, "status": "pass"}]
    tree = load_design(root)
    ledger = input_ledger(tree)
    assert ledger[key]["confidence"] == "catalog_reference"
    assert ledger[key]["reference"] == stock["datasheet"]
    assert not any(key in gap for gap in approval_gaps(tree, ledger, motion))
    for change in (dict(torque_n_mm=stock["torque_n_mm"] * 2), dict(datasheet="local notes"),
                   dict(catalog="custom/servo")):
        servo["bought"] = {**stock, **change}
        manifest.write_text(yaml.safe_dump(servo))
        tree = load_design(root)
        ledger = input_ledger(tree)
        assert ledger[key]["basis"] == "declared"
        assert ledger[key]["origin"] == "sg90/subsystem.yaml"
        assert "reference" not in ledger[key]
        assert any(key in gap for gap in approval_gaps(tree, ledger, motion))
    design["physical_sources"] = {key: dict(value=ledger[key]["value"], basis="measured", reference="trial 3")}
    path.write_text(yaml.safe_dump(design))
    tree = load_design(root)
    ledger = input_ledger(tree)
    assert ledger[key]["reference"] == "trial 3"
    assert not any(key in gap for gap in approval_gaps(tree, ledger, motion))


def test_motion_sources_match_current_values_and_replace_fallbacks(tmp_path):
    import yaml
    from tcad.calibration_evidence import approval_gaps, input_ledger
    from tcad.schema import load_design, SchemaError

    root = shutil.copytree(ARM, tmp_path / "arm", ignore=shutil.ignore_patterns("build", ".history"))
    path = root / "design.yaml"
    spec = yaml.safe_load(path.read_text())
    ledger = inspect_design(root)["calibration"]["inputs"]
    assert ledger["design.connections.elbow.fallback_damping_per_s"]["value"] == 1
    motion = [{"scenario": {"piece": "cup"}, "status": "pass"}]
    gaps = approval_gaps(load_design(root), ledger, motion)
    assert any("fallback damping" in reason for reason in gaps)
    assert any("torque_n_mm" in reason for reason in gaps)
    spec["connections"][2]["hinge"]["damping_n_mm_s_per_rad"] = 0
    spec["physical_sources"] = {
        f"design.connections.{key}": dict(value=value, basis="specified", reference="fixture A")
        for key, value in [("shoulder.hinge.drive.torque_n_mm", 59),
                           ("shoulder.hinge.drive.speed_deg_s", 600),
                           ("elbow.hinge.damping_n_mm_s_per_rad", 0)]
    }
    path.write_text(yaml.safe_dump(spec))
    tree = load_design(root)
    density = {k: r for k, r in input_ledger(tree).items() if k.endswith(".density_g_cm3")}
    assert density and any("density_g_cm3" in gap for gap in approval_gaps(tree, input_ledger(tree), motion))
    spec["physical_sources"].update({k: dict(value=r["value"], basis="specified", reference="fixture A")
                                     for k, r in density.items()})
    path.write_text(yaml.safe_dump(spec))
    tree = load_design(root)
    assert not approval_gaps(tree, input_ledger(tree), motion)
    benchmark = [{**motion[0], "execution": "benchmark"}]
    assert any("benchmark" in gap for gap in approval_gaps(tree, input_ledger(tree), benchmark))
    spec["connections"][1]["hinge"]["drive"]["torque_n_mm"] = 60
    path.write_text(yaml.safe_dump(spec))
    with pytest.raises(SchemaError, match="physical_sources"):
        load_design(root)


def test_controller_motion_needs_voltage_evidence_for_approval(tmp_path):
    import yaml
    from tcad.calibration_evidence import approval_gaps, input_ledger
    from tcad.schema import load_design

    root = shutil.copytree(ARM.parent / "computer_box", tmp_path / "computer", ignore=shutil.ignore_patterns("build"))
    path = root / "design.yaml"
    spec = yaml.safe_load(path.read_text())
    motion = [{"scenario": {"piece": "pointer"}, "status": "pass", "execution": "configured"}]

    def gaps():
        path.write_text(yaml.safe_dump(spec))
        tree = load_design(root)
        return approval_gaps(tree, input_ledger(tree), motion)

    assert any("Ideal supply" in gap for gap in gaps())
    spec["simulation_controllers"] = [spec.pop("simulation_controller")]
    motor = dict(joint="pointer_turn", idle_current_a=0.1, stall_current_a=1)
    spec["simulation_power"] = dict(max_current_a=2, actuators=[motor])
    assert any("Current limit only" in gap for gap in gaps())
    motor["rated_voltage_v"] = 5
    spec["simulation_power"]["battery"] = dict(full_voltage_v=5, empty_voltage_v=4, initial_soc=1,
                                                internal_resistance_ohm=0.1, capacity_ah=1, cutoff_v=3)
    missing = gaps()
    assert not any("powered motion approval" in gap for gap in missing)
    assert any("simulation_power.battery.full_voltage_v" in gap for gap in missing)


@pytest.mark.parametrize("bad", [True, False, "5", float("inf"), float("nan")])
def test_reject_coerced_and_nonfinite_measurements(bad):
    from tcad.schema import Drive, Hinge

    with pytest.raises(ValueError):
        Drive(torque_n_mm=bad)
    with pytest.raises(ValueError):
        Hinge(at_mm=[0, bad, 0], axis=[0, 1, 0], range_deg=[0, 90])
