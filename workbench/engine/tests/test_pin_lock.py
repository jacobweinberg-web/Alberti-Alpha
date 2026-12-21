"""Insertion, retention and released travel are separate claims."""

import shutil
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from build123d import Box, Cylinder, Pos

from tcad.coverage import coverage
from tcad.pin_lock import check_pin_lock
from tcad.pipeline import Built, Check, Joint, Report, criteria, run
from tcad.schema import SchemaError, load_design

EXAMPLE = Path(__file__).parents[2] / "examples/pin_clasp"


def test_pin_and_payload_at_opposite_poses(tmp_path):
    root = shutil.copytree(EXAMPLE, tmp_path / "case", ignore=shutil.ignore_patterns("build", ".history", ".tcad"))
    good, _ = run(root)
    assert good.to_json()["verdict"] == "passed"
    rows = {row["id"]: row for row in good.requirements}
    assert rows["STORE"]["evidence"]["method"] == "hinged_box_sweep"
    assert rows["LOCK"]["evidence"]["locked_trials"][0]["overlap_mm3"] > 0
    path = root / "lid/model.py"
    path.write_text(path.read_text().replace("Pos(5, -25, -4)", "Pos(5, -25, -2.5)"))
    bad, _ = run(root)
    lock = next(r for r in bad.requirements if r["id"] == "LOCK")
    assert bad.to_json()["verdict"] == "failed"
    assert lock["status"] == "fail"
    assert lock["evidence"]["released_motion"] == "pass"
    assert lock["evidence"]["pin_overlap_mm3"]["lid"] == pytest.approx(29.28076, abs=0.001)


@pytest.mark.parametrize("diameter", [3, 5])
def test_parallel_pin_requires_clear_entry_and_a_real_stop_in_both_directions(diameter):
    tree = load_design(EXAMPLE)
    req = next(r for r in tree.spec.requirements if r.pin_lock)
    spec = req.pin_lock
    spec.diameter_mm = diameter
    spec.center_mm = (0, 0, 0)
    joint = Joint(spec.joint, "hinge", "lid", ["lid"], (0, 48, 0), (-1, 0, 0), -90, 105,
                  0, None, None, None, [])
    motion = Check(f"motion:{joint.id}", "motion", joint.id, "pass", "Clear")
    plate = Box(8, 10, 10) - Cylinder((diameter + 0.4) / 2, 12, rotation=(0, 90, 0))
    parts = {k: Built(SimpleNamespace(spec=SimpleNamespace(id=k)), part=plate, world=Pos(x, 0, 0))
             for k, x in [("box", -5), ("lid", 5)]}

    def check():
        return check_pin_lock(req, tree, parts, [joint], [motion])

    assert check()["status"] == "pass"
    assert len(check()["evidence"]["locked_trials"]) == 2
    parts["wall"] = Built(SimpleNamespace(spec=SimpleNamespace(id="wall")), part=Pos(25, 0, 0) * Box(2, 8, 8))
    assert check()["status"] == "fail"
    spec.entry = "-x"
    assert check()["status"] == "pass"
    spec.length_mm = 8
    assert check()["status"] == "fail"
    spec.length_mm = 22
    joint.origin = (0, 15, 0)  # A centred pin collides but can float inside the two eyes.
    assert check()["status"] == "fail"
    joint.origin = (0, 0, 0)
    assert check()["status"] == "fail"
    joint.origin = (0, 48, 0)
    assert check_pin_lock(req, tree, parts, [joint], [])["status"] == "not_checked"
    assert check_pin_lock(req, tree, parts, [joint], [Check(motion.id, "motion", joint.id, "fail", "jam")])["status"] == "fail"


def test_pin_claim_without_check_and_unreachable_payload(tmp_path):
    tree = load_design(EXAMPLE)
    before = criteria(tree)
    tree.spec.connections[0].hinge.range_deg = (0, 110)
    assert criteria(tree) != before
    tree.spec.requirements = [r for r in tree.spec.requirements if not r.pin_lock]
    assert any("pin_lock_error_mm3" in s for s in coverage(tree, Report("case"))["unresolved_limits"])
    manifest = yaml.safe_load((EXAMPLE / "design.yaml").read_text())
    manifest["connections"][0]["hinge"]["range_deg"] = [0, 90]
    (tmp_path / "design.yaml").write_text(yaml.safe_dump(manifest))
    with pytest.raises(SchemaError, match="open_deg"):
        load_design(tmp_path)
