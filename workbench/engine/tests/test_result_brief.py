import hashlib
import json
import shutil
from pathlib import Path

import pytest
import yaml

from tcad.cli import main, selection_context
from tcad.history import source_digest
from tcad.provenance import physics_identity
from tcad.pipeline import criteria, fingerprint, run, write_brief
from tcad.schema import SchemaError, load_design


@pytest.fixture
def root(tmp_path: Path) -> Path:
    return shutil.copytree(Path(__file__).parents[2] / "examples/plate_bracket", tmp_path / "bracket",
                           ignore=shutil.ignore_patterns("build", ".tcad", ".history", "__pycache__"))


def test_mass_without_a_target_does_not_create_a_pass(root: Path) -> None:
    path = root / "design.yaml"
    spec = yaml.safe_load(path.read_text(encoding="utf8"))
    del spec["budgets"]
    spec["requirements"] = [r for r in spec["requirements"] if r["metric"] != "mass_g"]
    path.write_text(yaml.safe_dump(spec), encoding="utf8")
    report, _ = run(root)
    brief = json.loads((root / "build/brief.json").read_text(encoding="utf8"))
    assert report.mass_g is not None and report.mass_g > 0
    assert brief["mass_g"] == report.mass_g
    assert brief["source_sha256"] == report.source_sha256
    assert brief["report_sha256"] == hashlib.sha256((root / "build/report.json").read_bytes()).hexdigest()
    assert report.requirements[0]["evidence"] == {"method": "calculated", "physically_validated": False}
    assert brief["verdict"] == "incomplete"


def test_passing_box_loses_verdict_after_material_edit(tmp_path: Path) -> None:
    box = shutil.copytree(Path(__file__).parents[2] / "examples/hinged_box", tmp_path / "box",
                          ignore=shutil.ignore_patterns("build", ".tcad", ".history", "__pycache__"))
    report, _ = run(box)
    assert report.to_json()["verdict"] == "passed"
    for material in box.glob("*/subsystem.yaml"):
        material.write_text(material.read_text().replace("1.24", "7.85"))
    write_brief(load_design(box), [])
    brief = json.loads((box / "build/brief.json").read_bytes())
    assert brief["verdict"] is None and brief["mass_g"] is None and brief["results"] == []
    assert brief["source_sha256"] is None and brief["report_sha256"] is None
    assert "Build again" in brief["open"][0]
    rebuilt, _ = run(box)
    assert rebuilt.to_json()["verdict"] == "failed"
    assert rebuilt.mass_g > 300


def _brief_identity(tree):
    from tcad import objectives
    record, _ = objectives.baseline(tree, {}, criteria(tree), False)
    model = tree.root / "build/model.glb"
    model.write_bytes(b"brief fixture")
    return dict(design=tree.spec.id, model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
                objectives_sha256=hashlib.sha256((tree.root / ".tcad/objectives.json").read_bytes()).hexdigest(),
                objective_stamp=objectives.stamp(tree, record))


def test_brief_reports_current_results_and_never_confuses_piece_and_design_mass(root: Path) -> None:
    tree = load_design(root)

    def brief():
        write_brief(tree, [])
        return json.loads((root / "build/brief.json").read_text(encoding="utf8"))

    assert brief()["results"] == []
    report = {
        **_brief_identity(tree),
        "source_sha256": source_digest(tree), "physics_sha256": physics_identity(False)[0],
        "requirements_sha256": fingerprint(criteria(tree)), "ok": False,
        "requirements": [{"id": "REQ-MASS", "statement": "Mass under 150 g", "status": "fail",
                          "value": 160, "detail": "160 g", "solver": {"unused": "metadata"}}],
        "budgets": [{"subject": "base_plate", "metric": "mass_g", "status": "pass",
                     "value": 40, "detail": "40 of 80 g"}],
        "checks": [{"kind": "stand", "subject": "plate_bracket", "status": "not_checked",
                    "detail": "Missing centre of mass"}],
    }
    path = root / "build/report.json"
    path.write_text(json.dumps(report))
    result = brief()
    assert result["mass_g"] == 160
    assert result["results"] == [
        {"label": "Mass under 150 g", "detail": "160 g", "status": "fail"},
        {"label": "Mass limit for base plate", "detail": "40 of 80 g", "status": "pass"},
        {"label": "Balance (plate bracket)", "detail": "Missing centre of mass", "status": "not_checked"},
    ]
    report["requirements"] = []
    path.write_text(json.dumps(report))
    assert brief()["mass_g"] is None
    report["budgets"].append({"subject": tree.spec.id, "metric": "mass_g", "status": "pass",
                              "value": 130, "detail": "130 of 150 g"})
    path.write_text(json.dumps(report))
    assert brief()["mass_g"] == 130
    report["budgets"] = []
    report["mass_g"] = 128.5
    path.write_text(json.dumps(report))
    assert brief()["mass_g"] == 128.5
    report["physics_sha256"] = "outdated"
    path.write_text(json.dumps(report))
    outdated = brief()
    assert outdated["verdict"] is None and outdated["results"] == []
    assert "verification engine" in outdated["open"][0]
    report["physics_sha256"] = physics_identity(False)[0]
    report["requirements_sha256"] = "outdated"
    path.write_text(json.dumps(report))
    stale = brief()
    assert stale["results"] == [] and stale["mass_g"] is None and stale["verdict"] is None


def test_simulation_brief_keeps_both_rates_and_only_current_evidence(tmp_path):
    arm = shutil.copytree(Path(__file__).parents[2] / "examples/robot_arm", tmp_path / "arm",
                          ignore=shutil.ignore_patterns("build", ".tcad", ".history", "__pycache__"))
    tree = load_design(arm)
    write_brief(tree, [])
    case = tree.spec.requirements[2].model_dump(exclude_none=True)
    report = {
        **_brief_identity(tree),
        "source_sha256": source_digest(tree), "physics_sha256": physics_identity(True)[0],
        "requirements_sha256": fingerprint(criteria(tree)), "ok": True,
        "requirements": [{**case, "status": "not_checked", "detail": "criteria disagree",
                          "model_sha256": "same", "step_hz": 240, "measurement": {"max_base_tilt_deg": 1.9},
                          "criteria": {"max_base_tilt_deg": True},
                          "refinement": {"model_sha256": "same", "step_hz": 480,
                                         "measurement": {"max_base_tilt_deg": 2.1},
                                         "criteria": {"max_base_tilt_deg": False}}}],
    }
    path = arm / "build/report.json"
    path.write_text(json.dumps(report))
    write_brief(tree, [])
    brief = arm / "build/brief.json"
    row, = json.loads(brief.read_bytes())["simulations"]
    assert row["status"] == "not_checked"
    assert row["trials"] == [
        {"hz": hz, "metrics": [{"key": "max_base_tilt_deg", "limit": 2, "value": v, "passed": passed}]}
        for hz, v, passed in [(240, 1.9, True), (480, 2.1, False)]
    ]
    report["physics_sha256"] = "old"
    path.write_text(json.dumps(report))
    write_brief(tree, [])
    assert json.loads(brief.read_bytes())["simulations"] == []


def test_strict_mode_refuses_incomplete_build_and_export(root, tmp_path, capsys):
    assert main(["build", str(root), "--require-pass", "--json"]) == 1
    assert json.loads(capsys.readouterr().out)["verdict"] == "incomplete"
    out = tmp_path / "kit"
    assert main(["export", str(root), "--require-pass", "--out", str(out)]) != 0
    assert not out.exists()


def test_selection_refuses_old_face_after_edit(root):
    _, tree = run(root)
    face = "bracket/face:mount_holes[0]"
    assert selection_context(tree, face)["entity"]["id"] == face
    model = root / "bracket/model.py"
    model.write_text(model.read_text().replace("HOLE_SPACING = 40", "HOLE_SPACING = 50"))
    with pytest.raises(SchemaError, match="tcad build"):
        selection_context(load_design(root), face)


def test_interrupted_history_publication_keeps_current_and_redo(root, monkeypatch):
    from tcad import history

    tree = load_design(root)
    build = root / "build"
    build.mkdir(exist_ok=True)
    model = build / "model.glb"
    model.write_bytes(b"one")
    assert history.record(tree, True) == 1
    note = root / "bracket/notes.md"
    note.write_text("redo")
    assert history.record(tree, True) == 2
    folder = root / history.HISTORY_DIR
    index_path = folder / history.INDEX_FILE
    index = json.loads(index_path.read_bytes())
    index_path.write_text(json.dumps({**index, "current": 1}))
    original = index_path.read_bytes()
    note.unlink()
    model.write_bytes(b"refreshed")

    def interrupted(*_):
        raise OSError("disk full")

    for target, name in [(history.shutil, "copy2"), (history.os, "replace")]:
        with monkeypatch.context() as patch:
            patch.setattr(target, name, interrupted)
            with pytest.raises(OSError, match="disk full"):
                history.record(tree, True)
        assert index_path.read_bytes() == original
        assert (folder / "0001/build/model.glb").read_bytes() == b"one"
        assert (folder / "0002/bracket/notes.md").read_text() == "redo"

    refreshed = history.record(tree, True)
    assert (folder / f"{refreshed:04d}/build/model.glb").read_bytes() == b"refreshed"
    assert [v["n"] for v in json.loads(index_path.read_bytes())["versions"]] == [refreshed, 2]
    note.write_text("branch")
    with monkeypatch.context() as patch:
        patch.setattr(history.os, "replace", interrupted)
        with pytest.raises(OSError, match="disk full"):
            history.record(tree, True)
    assert (folder / "0002/bracket/notes.md").read_text() == "redo"
    branch = history.record(tree, True)
    assert [v["n"] for v in json.loads(index_path.read_bytes())["versions"]] == [refreshed, branch]
    assert not (folder / "0002").exists()


def test_blind_review_is_bound_to_views_and_cannot_override_engineering(root, tmp_path, monkeypatch, capsys):
    import sys
    from PIL import Image
    from tcad.engineering_tools import call

    reviewer = tmp_path / "reviewer.py"
    reviewer.write_text("""
import json, sys, base64
from pathlib import Path
data = json.load(sys.stdin)
assert "verdict" not in data["packet"] and "checks" not in data["packet"]
assert data["packet"]["purpose"] == "A bracket with a 78 mm wide base"
assert all(base64.b64decode(image).startswith(b"\\x89PNG") for image in data["png_base64"].values())
assert {"front.png", "right.png", "silhouette.png"} <= set(data["png_base64"])
with Path(__file__).with_suffix(".log").open("a") as calls:
    print(data["packet_sha256"], file=calls)
findings = []
if data["packet"]["form"]["mesh_span_mm"]["width"] > 78:
    findings.append(dict(view="silhouette.png", observation="The base is wider than the requested 78 mm.",
                         investigate="Narrow the base to 78 mm and recheck the front outline."))
print(json.dumps(dict(reviewer="test", packet_sha256=data["packet_sha256"], status="issues" if findings else "clear",
                      inspected=list(data["png_base64"]), findings=findings)))
""")
    monkeypatch.setenv("TCAD_VISION_COMMAND", json.dumps([sys.executable, str(reviewer)]))
    (root / "visual-brief.txt").write_text("A bracket with a 78 mm wide base")
    assert main(["build", str(root), "--json"]) == 1
    before = json.loads(capsys.readouterr().out)["visual_review"]
    assert before["status"] == "issues" and before["findings"][0]["view"] == "silhouette.png"
    assert before["brief_source"] == "visual-brief.txt"
    assert before["form"]["mesh_span_mm"] == {"width": 80, "depth": 60, "height": 51}
    with Image.open(Path(before["folder"]) / "silhouette.png") as image:
        assert image.mode == "L"
        half = image.width // 2
        panels = [image.crop((x, 0, x + half, image.height)).point(lambda p: p < 128).getbbox()
                  for x in (0, half)]
        front, side = panels
        assert front[1::2] == side[1::2]
        assert (front[2] - front[0]) / (side[2] - side[0]) == pytest.approx(80 / 60, abs=0.01)
    assert main(["visual", str(root)]) == 1
    assert json.loads(capsys.readouterr().out)["packet_sha256"] == before["packet_sha256"]
    plate = root / "base_plate/model.py"
    plate.write_text(plate.read_text().replace("80, 60, 6", "78, 60, 6"))
    assert main(["build", str(root), "--json", "--require-visual"]) == 1
    result = json.loads(capsys.readouterr().out)
    assert result["verdict"] == "incomplete"
    visual = result["visual_review"]
    assert visual["status"] == "clear" and not visual["engineering_verification"]
    assert visual["packet_sha256"] != before["packet_sha256"]
    assert reviewer.with_suffix(".log").read_text().splitlines() == [before["packet_sha256"], visual["packet_sha256"]]
    assert call("tcad_visual", {"view": "front.png"}, root)["result"]["png_base64"].startswith("iVBOR")
    assert call("tcad_visual", {"view": "../report.json"}, root)["status"] == "error"
    (Path(visual["folder"]) / "front.png").write_bytes(b"changed")
    assert call("tcad_visual", {}, root)["status"] == "error"


def test_motion_views_and_strict_visual_export(tmp_path, monkeypatch, capsys):
    from tcad.visual_review import packet_for

    monkeypatch.delenv("TCAD_VISION_COMMAND", raising=False)
    box = shutil.copytree(Path(__file__).parents[2] / "examples/computer_box", tmp_path / "box",
                          ignore=shutil.ignore_patterns("build", ".tcad", ".history", "__pycache__"))
    path = box / "design.yaml"
    path.write_text(path.read_text().replace("mounted: a bench clamp on the controller housing", ""))
    with monkeypatch.context() as patch:
        def overlap(*args, **kwargs):
            raise ValueError("Playback unavailable. Check initial collisions.")

        patch.setattr("tcad.visual_review.playback_frames", overlap)
        assert main(["build", str(box), "--json", "--require-visual"]) == 1
        blocked = json.loads(capsys.readouterr().out)
        static = blocked["visual_review"]
        assert static["status"] == "unavailable" and "packet_sha256" not in static
        assert static["playback"] == "unavailable"
        assert "initial collisions" in static["error"] and "silhouette.png" in static["views"]
        assert {p.name for p in Path(static["folder"]).iterdir()} == set(static["views"])
        assert not any(name.startswith(("motion-", "simulation-")) for name in static["views"])
        with pytest.raises(ValueError, match="Missing or invalid packet.json"):
            packet_for(load_design(box), blocked)

    assert main(["build", str(box), "--json"]) == 0
    result = json.loads(capsys.readouterr().out)
    visual = result["visual_review"]
    assert visual["status"] == "pending"
    assert visual["playback"] == "sampled"
    assert visual["brief_source"] == "design.purpose"
    folder = Path(visual["folder"])
    assert (folder / "motion-1-2.png").read_bytes() != (folder / "isometric.png").read_bytes()
    packet = json.loads((folder / "packet.json").read_bytes())
    assert packet["poses"]["simulation-5.png"]["seconds"] == 3
    (folder / "packet.json").write_text(json.dumps({**packet, "playback": "unavailable"}))
    with pytest.raises(ValueError, match="Required playback"):
        packet_for(load_design(box), result)
    (folder / "packet.json").write_text(json.dumps(packet))
    out = tmp_path / "kit"
    assert main(["export", str(box), "--require-visual", "--out", str(out)]) != 0
    assert not out.exists()
    record = dict(packet_sha256=visual["packet_sha256"], reviewer="test", status="clear",
                  inspected=visual["views"][:-1], findings=[])
    path = tmp_path / "review.json"
    path.write_text(json.dumps(record))
    assert main(["visual", str(box), "--submit", str(path)]) == 2
    record["inspected"] = visual["views"]
    path.write_text(json.dumps(record))
    assert main(["visual", str(box), "--submit", str(path)]) == 0
    assert main(["export", str(box), "--require-visual", "--out", str(out)]) == 0
    (box / "visual-brief.txt").write_text("Changed target")
    assert main(["visual", str(box), "--submit", str(path)]) == 2
