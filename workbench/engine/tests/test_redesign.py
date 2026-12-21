import json
import shutil
import sys
from pathlib import Path

import pytest
from build123d import import_step

from tcad.cli import main

TRAY = Path(__file__).parents[2] / "examples/auto_shelf"


def test_visual_redesign_rechecks_passing_geometry_before_selection(tmp_path, monkeypatch):
    tray = shutil.copytree(TRAY, tmp_path / "tray", ignore=shutil.ignore_patterns("build", ".tcad", ".history"))
    spec = tray / "design.yaml"
    spec.write_text(spec.read_text().replace("max: 25", "max: 35"))
    (tray / "visual-brief.txt").write_text("Add visible parallel channels.")
    reviewer = tmp_path / "reviewer.py"
    reviewer.write_text("""
import json, sys
from pathlib import Path
data = json.load(sys.stdin)
packet = data["packet"]
assert "verdict" not in packet and packet["purpose"] == "Add visible parallel channels."
first = Path(__file__).with_suffix(".digest")
findings = []
if first.exists():
    assert first.read_text() != packet["images"]["top.png"]
else:
    first.write_text(packet["images"]["top.png"])
    findings.append(dict(view="top.png", observation="The tray floor is flat.",
                         investigate="Cut parallel channels and recheck their depth."))
print(json.dumps(dict(reviewer="fixture", inspected=list(packet["images"]), packet_sha256=data["packet_sha256"],
                      status="issues" if findings else "clear", findings=findings)))
""")
    designer = tmp_path / "designer.py"
    designer.write_text("""
import json, sys
request = json.load(sys.stdin)
assert request["visual_brief"] == "Add visible parallel channels."
assert request["attempts"][0]["visual_review"]["findings"][0]["view"] == "top.png"
print(json.dumps({"reason": "Expose two grooves in the floor", "operations": [
    {"op": "cut", "shape": "box", "origin": [-50, y, 2], "size": [100, 4, 2]} for y in (-10, 6)
]}))
""")
    out = tmp_path / "results"
    command = ["redesign", str(tray), "--piece", "tray", "--out", str(out), "--require-visual",
               "--attempts", "2", "--agent", sys.executable, str(designer)]
    monkeypatch.delenv("TCAD_VISION_COMMAND", raising=False)
    assert main(command) == 2 and not out.exists()
    monkeypatch.setenv("TCAD_VISION_COMMAND", json.dumps([sys.executable, str(reviewer)]))
    assert main(command) == 0
    result = json.loads((out / "comparison.json").read_bytes())
    assert result["selected"] == "trial-01"
    assert [(t["verdict"], t["visual_review"]["status"]) for t in result["attempts"]] == [
        ("passed", "issues"), ("passed", "clear")
    ]
    assert not (tray / "build").exists()
    assert (out / "package/assembly.step").is_file()


def test_agent_revises_after_feedback_and_exports_the_verified_geometry(tmp_path):
    adapter = tmp_path / "designer.py"
    adapter.write_text("""
import json, sys
from pathlib import Path

request = json.load(sys.stdin)
assert request["piece"] == "tray" and request["schema"]["properties"]["operations"]
assert "params.json" in request["original_source"]
last = request["attempts"][-1]
assert last["verdict"] == "failed" and "REQ-MASS" in last["issues"][0]
assert last["measurements"]["REQ-WIDTH"] == 120
print(Path(sys.argv[1]).read_text().splitlines()[0 if last["mass_g"] > 28 else 1])
""")
    out = tmp_path / "results"
    assert main(["redesign", str(TRAY), "--piece", "tray", "--out", str(out),
                 "--agent", sys.executable, str(adapter), str(TRAY / "channels.jsonl")]) == 0
    comparison = json.loads((out / "comparison.json").read_bytes())
    assert comparison["selected"] == "trial-02"
    assert [a["mass_g"] for a in comparison["attempts"]] == pytest.approx([28.90688, 26.3624, 23.81792])
    for trial in comparison["attempts"]:
        report = json.loads((out / trial["folder"] / "build/report.json").read_bytes())
        assert all(report[key] == value for key, value in comparison["reference"].items())
    assert report == json.loads((out / "package/report.json").read_bytes())
    part = import_step(out / "package/parts/part_tray.step")
    assert len(part.solids()) == 1
    assert part.bounding_box().size.X == pytest.approx(120)
    assert part.volume * 1.24 / 1000 == pytest.approx(23.81792)


def test_rejects_code_and_out_of_bounds_shape_without_export(tmp_path):
    out = tmp_path / "results"
    proposals = tmp_path / "replies.jsonl"
    feature = {"op": "cut", "shape": "box", "origin": [50, -30, -1], "size": [20, 60, 20]}
    reply = {"reason": "Remove an entire end", "operations": [feature]}
    proposals.write_text(json.dumps({**reply, "source": "raise Exception()"}) + "\n" + json.dumps(reply))
    assert main(["redesign", str(TRAY), "--piece", "tray", "--out", str(out),
                 "--proposals", str(proposals)]) == 1
    comparison = json.loads((out / "comparison.json").read_bytes())
    assert [a["verdict"] for a in comparison["attempts"]] == ["failed", "rejected", "failed"]
    assert "bounding box" in str(comparison["attempts"][-1]["issues"])
    assert comparison["selected"] is None and not (out / "package").exists()
