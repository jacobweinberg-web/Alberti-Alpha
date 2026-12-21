import asyncio
import json
from pathlib import Path
import shutil
import sys

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from tcad.cli import main
from tcad.engineering_tools import call, describe, TOOLS

EXAMPLES = Path(__file__).parents[2] / "examples"


def test_rocking_tool_requires_trusted_rebuild_and_reports_conditional_variation():
    design = EXAMPLES / "tipping" / "weighted_block"
    edge = {"stiffness_n_m": 200_000, "damping_ns_m": 100, "friction": .15}
    args = {"angle_deg": 2, "static_friction": 0, "positive_edge": {"setback_mm": 1},
            "dynamic": {"negative_edge": edge, "positive_edge": edge, "duration_s": .2}}
    assert call("tcad_rocking", args, design)["status"] == "error"
    response = call("tcad_rocking", args, design, trusted_build=True)
    assert response["status"] == "completed", response
    result = response["result"]
    assert result["prediction"]["status"] == "slip_required"
    assert result["conditional_sticking_variation"]["offsets"]["positive_setback_mm"] == (0, 1)
    assert result["dynamic"]["trace"]
    assert not response["engineering_verification"]


def test_catalog_hardware_can_be_added_and_rebuilt(tmp_path, capsys):
    from tcad.cli import init_design
    from tcad.pipeline import run
    from tcad.schema import Fasten

    rows = call("tcad_parts", {"query": "M2 screws"})["result"]["parts"]
    assert rows and {row["size"] for row in rows} == {"M2"}
    bolt, = call("tcad_parts", {"query": "bolt/m4x16"})["result"]["parts"]
    assert Fasten(**bolt["fasten"]).head == "hex"
    root = tmp_path / "hardware"
    init_design(root, "hardware")
    for key in [bolt["id"], "screw/m2_5x10", "nut/m4", "washer/m4", "washer/m4", "spacer/m4x5"]:
        assert main(["add", str(root), key, "--json"]) == 0
        added = json.loads(capsys.readouterr().out)
        assert added["catalog"] == key
        assert Path(added["manifest"]) == root / added["id"] / "subsystem.yaml"
    report, tree = run(root)
    assert set(tree.by_id()) - {"body"} == {"bolt_m4x16", "screw_m2_5x10", "nut_m4", "washer_m4", "washer_m4_2", "spacer_m4x5"}
    checks = {c.id: c.status for c in report.checks}
    assert all(checks[f"rebuild:{piece}"] == "pass" for piece in tree.by_id())


def test_generated_parts_have_unique_ids_and_rebuild_with_local_tags(tmp_path):
    import yaml
    from tcad.hardware_catalog import generated_parts, materialize
    from tcad.pipeline import Report, _rebuild
    from tcad.schema import load_design

    rows = call("tcad_parts", {})["result"]["parts"]
    assert len({row["id"] for row in rows}) == len(rows)
    pieces = [materialize(tmp_path, item, module).name for item, module in generated_parts() if module]
    manifest = {"schema": "tcad/design@0", "id": "library", "name": "Library",
                "purpose": "Review", "subsystems": pieces}
    (tmp_path / "design.yaml").write_text(yaml.safe_dump(manifest), encoding="utf-8")
    tree = load_design(tmp_path)
    report = Report("library")
    built = _rebuild(tree, report, None)
    assert not [check for check in report.checks if check.status != "pass"]
    assert not report.open
    for piece in built.values():
        assert piece.node.spec.bought.unconfirmed
        assert any(entity.tag for entity in piece.entities)

    from build123d import Pos, Rot
    from tcad.shaft_fit import shaft_checks

    shaft = built["shaft_d8x100_grooved"]
    shaft.world = Rot(Y=90)

    def seating(name, z, x=0):
        piece = built[name]
        piece.world = shaft.world * Pos(x, 0, z)
        return [check.status for check in shaft_checks({shaft.id: shaft, name: piece}) if check.kind == "shaft_fit"]

    assert seating("retaining_ring_d8", 95.05) == ["pass"]
    assert seating("retaining_ring_d8", 94.95) == ["fail"]
    assert seating("linear_bearing_lm8uu", 65) == ["pass"]
    assert seating("linear_bearing_lm8uu", 99) == ["fail"]
    assert seating("linear_bearing_lm8uu", 65, 0.5) == ["not_checked"]
    assert seating("collar_d10", 20) == ["fail"]
    assert seating("coupler_rigid_5x8", -15) == ["not_checked", "pass"]
    assert seating("coupler_rigid_8x8", 20) == ["fail", "fail"]

    from tcad.schema import AxialPlay

    sleeve = built["linear_bearing_lm8uu"]
    collar = built["collar_d8"]
    ring = built["retaining_ring_d8"]
    coupling = built["coupler_rigid_5x8"]
    for part, z in [(sleeve, 71), (collar, 60.95), (ring, 95.05), (coupling, -15)]:
        part.world = shaft.world * Pos(Z=z)
    sleeve.node.spec.axial_play = AxialPlay(max_mm=0.15)
    sleeve.node.spec.width_tolerance_mm = 0.02
    collar.node.spec.stop_face_tolerance_mm = 0.02

    def checks(*parts):
        return {c.id: c for c in shaft_checks({p.id: p for p in (shaft, sleeve, *parts)})}

    assert checks(collar)["shaft_retention:linear_bearing_lm8uu"].status == "fail"
    stack = "shaft_stack:linear_bearing_lm8uu"
    assert checks(collar, ring)[stack].status == "not_checked"
    ring.node.spec.stop_face_tolerance_mm = 0.05
    results = checks(collar, ring, coupling)
    assert results[stack].status == "fail"
    assert "0.01 to 0.19 mm" in results[stack].detail
    assert results["shaft_dependency:collar_d8:bore"].status == "fail"
    assert results["shaft_torque:coupler_rigid_5x8"].status == "fail"
    order = results["shaft_sequence:shaft_d8x100_grooved"]
    assert order.status == "not_checked" and "Withhold retaining_ring_d8" in order.detail
    assert "collar_d8 from +Z, then linear_bearing_lm8uu from +Z" in order.detail
    sleeve.node.spec.axial_play = AxialPlay(max_mm=0.2, max_center_offset_mm=0)
    centering = "shaft_centering:linear_bearing_lm8uu"
    centered = checks(collar, ring)
    assert centered[stack].status == centered[centering].status == "pass"
    sleeve.world = shaft.world * Pos(Z=70.96)
    off_center = checks(collar, ring)
    assert off_center[stack].status == "pass"
    assert off_center[centering].status == "fail"
    # The same 0.1 mm of total groove clearance can now all move toward the bearing.
    ring.world = shaft.world * Pos(Z=95.1)
    sleeve.node.spec.axial_play = AxialPlay(max_mm=0.3)
    edge = checks(collar, ring)[stack]
    assert edge.status == "fail" and "0.1 mm toward -Z" in edge.detail


def test_exact_shaft_query_distinguishes_grooves_and_coupler_ends():
    def choices(key):
        shaft, = call("tcad_parts", {"query": key})["result"]["parts"]
        return {row["id"]: row for row in shaft["nominal_mates"]}

    plain = choices("shaft/d8x100")
    assert "bearing/b608" in plain and "bearing/b625" not in plain
    assert plain["coupler/rigid_5x8"]["ends"] == ["output"]
    assert "retaining_ring/d8" not in plain
    assert choices("shaft/d8x100_grooved")["retaining_ring/d8"]["groove_base_z_mm"] == 95.05


def test_compatible_tool_inputs_and_compact_structural_evidence():
    for name in TOOLS:
        assert describe(name)["inputSchema"]["type"] == "object"
    study = json.loads((EXAMPLES / "solid_block/study.json").read_text())
    study["displacement_references"][0]["expected_mm"] = 0.1
    result = call("tcad_solid", study)
    assert result["status"] == "completed"
    assert not result["engineering_verification"]
    assert not result["result"]["displacement_comparisons"][0]["within_tolerance"]
    assert "element_stresses_mpa" not in result["result"]
    assert call("tcad_cantilever", study)["status"] == "error"


def test_rejected_arguments_are_machine_readable(tmp_path, capsys):
    path = tmp_path / "args.json"
    path.write_text('{"kind":"design","kind":"subsystem"}')
    assert main(["tools", "call", "tcad_design_schema", "--input", str(path)]) == 2
    assert "Duplicate" in json.loads(capsys.readouterr().out)["errors"][0]["message"]
    assert call("tcad_cantilever", {"schema": "tcad.cantilever/1"})["errors"][0]["field"]
    assert call("tcad_inspect", {"design": "."})["status"] == "error"


def test_stdio_inspection_withholds_stale_pass_and_diagnoses_rebuilt_lid(tmp_path):
    from tcad.pipeline import run

    root = shutil.copytree(EXAMPLES / "sliding_case", tmp_path / "case",
                           ignore=shutil.ignore_patterns("build", ".history", ".tcad", "__pycache__"))
    passed, _ = run(root)
    assert passed.to_json()["verdict"] == "passed"

    async def exercise():
        params = StdioServerParameters(command=sys.executable, cwd=tmp_path, args=[
            "-m", "tcad.cli", "tools", "serve", "--design", str(root)])
        async with stdio_client(params) as (reader, writer):
            async with ClientSession(reader, writer) as client:
                await client.initialize()

                async def inspect():
                    response = await client.call_tool("tcad_inspect", {})
                    assert not response.isError
                    assert not response.structuredContent["engineering_verification"]
                    return response.structuredContent["result"]["last_build"]

                current = await inspect()
                assert current["inputs_match"] and current["verdict"] == "passed"
                assert current["not_checked"] and not current["unchecked"]
                source = root / "base/model.py"
                original = source.read_text(encoding="utf-8")
                marker = tmp_path / "executed"
                source.write_text(f"from pathlib import Path\nPath({str(marker)!r}).touch()", encoding="utf-8")
                stale = await inspect()
                assert not marker.exists()
                assert not stale["inputs_match"] and stale["verdict"] is None
                assert stale.get("reported_verdict") != "passed"
                assert stale["stale_reason"] and "retention" not in stale and "requirements" not in stale
                assert any("tcad build" in action for action in stale["next_actions"])

                # Raise both lips above the permitted play while preserving free travel.
                source.write_text(original.replace("17.4", "17.7").replace("2, 2.4,", "2, 2.7,"), encoding="utf-8")
                manifest = root / "design.yaml"
                manifest.write_text(manifest.read_text(encoding="utf-8").replace("max: 70", "max: 40")
                                    + "\nbudgets: {mass_g: 1, cost_usd: 10}\n", encoding="utf-8")
                failed, _ = await asyncio.to_thread(run, root)
                result = await inspect()
                assert result["verdict"] == failed.to_json()["verdict"] == "failed"
                assert result["open"] == failed.open
                assert {row.get("id", row.get("metric")) for row in result["failures"]} == {
                    "slide_retention:lid_slide", "REQ-LENGTH", "mass_g"}
                assert [row["metric"] for row in result["unchecked"]] == ["cost_usd"]
                pull, = result["retention"]
                assert pull["status"] == "fail" and pull["target"]["max_play_mm"] == 0.5
                assert pull["guidance"] in result["next_actions"]

    asyncio.run(exercise())


def test_stdio_discovery_and_recovery():
    async def exercise():
        params = StdioServerParameters(command=sys.executable, args=[
            "-m", "tcad.cli", "tools", "serve", "--design", str(EXAMPLES / "robot_arm")])
        async with stdio_client(params) as (reader, writer):
            async with ClientSession(reader, writer) as client:
                await client.initialize()
                catalog = await client.list_tools()
                assert set(t.name for t in catalog.tools) == TOOLS.keys() - {"tcad_step_solid", "tcad_rocking"}
                parts = await client.call_tool("tcad_parts", {"query": "M4 washer"})
                assert parts.structuredContent["result"]["parts"][0]["id"] == "washer/m4"
                override = await client.call_tool("tcad_inspect", {"path": ".."})
                assert override.isError
                inspection = await client.call_tool("tcad_inspect", {})
                assert not inspection.isError
                assert inspection.structuredContent["result"]["design"]["id"] == "robot_arm"
                args = json.loads((EXAMPLES / "cantilever/study.json").read_text())
                trial = await client.call_tool("tcad_cantilever", args)
                assert trial.structuredContent == call("tcad_cantilever", args)
                assert trial.structuredContent["result"]["section_response"]["yielded"]
                sample = json.loads((EXAMPLES / "actuator_calibration/synthetic_servo.json").read_text())
                fitted = await client.call_tool("tcad_calibrate", sample)
                assert fitted.structuredContent["result"]["synthetic"]
                assert fitted.structuredContent["result"]["held_out_within_tolerance"]
                assert not fitted.structuredContent["engineering_verification"]
                sample["held_out_tolerance_pct"] = 0.1
                tighter = await client.call_tool("tcad_calibrate", sample)
                assert not tighter.structuredContent["result"]["held_out_within_tolerance"]
                assert tighter.structuredContent["result"]["load_coverage"]["extrapolation"]["over_percent"] > 0
                rubber = json.loads((EXAMPLES / "tipping/contact/p0.json").read_bytes())
                contact = await client.call_tool("tcad_contact_calibrate", rubber)
                assert not contact.isError and not contact.structuredContent["engineering_verification"]
                result = contact.structuredContent["result"]
                assert "dynamic_edge" not in result and not result["source"]["synthetic"]
                # Independent peak ratios and the fixed-window sliding level for P0 / smooth.
                assert 1.317 < result["parameters"]["static_friction"] < 1.319
                assert 1.15 < result["parameters"]["friction"] < 1.16
                assert {t["run_id"] for t in result["traces"] if t["role"] == "held_out"} == {"p0-3"}
    asyncio.run(asyncio.wait_for(exercise(), timeout=60))
