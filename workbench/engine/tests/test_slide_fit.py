"""Physical running fit is separate from collision-free motion."""

import shutil
from pathlib import Path

from build123d import Box, Pos, Rot

from tcad.pipeline import run
from tcad.slide_fit import slide_fit, slide_retention


def test_slide_capture_requires_both_inward_lips_through_the_full_stroke():
    turn = Rot(90, 0, 0)
    lid = turn * Box(10, 10, 2)
    lip = Box(10, 2, 1)
    left = Pos(0, -5, 2) * lip
    right = Pos(0, 5, 2) * lip

    def measure(*guides):
        return slide_retention([lid], [turn * g for g in guides], (1, 0, 0), [0, 4, 8], (0, -1, 0), 0.5)

    assert measure(left, right)[0] == "pass"
    assert measure(left)[0] == "fail"
    assert measure(left, Pos(0, 1, 0) * right)[0] == "fail"  # edge contact only
    assert measure(left, Pos(0, 0, 0.1) * right)[0] == "fail"  # beyond allowed lift
    assert measure(Pos(0, 0, 2) * Box(10, 8, 1))[0] == "fail"  # centre obstacle
    status, detail = measure(left, Pos(-3, 0, 0) * right)
    assert status == "fail" and "8 mm of travel" in detail


def test_opposing_slide_guides():
    lid = Box(56, 31.4, 2)
    rim = Pos(27, 0, -2) * Box(2, 36, 2)
    lip = Pos(0, 16.5, 2) * Box(56, 3, 2)

    def measure(guides, target=None):
        return slide_fit([lid], [rim, *guides], (1, 0, 0), [0, 16, 32], target)

    assert measure([]) is None
    assert measure([], 0.2)[0] == "not_checked"
    assert measure([lip])[0] == "fail"
    raised = Pos(0, 0, 0.25) * lip
    assert measure([raised], 0.25)[0] == "pass"
    assert measure([raised], 0.3)[0] == "fail"
    # A coplanar edge without a bearing patch cannot block vertical motion.
    assert measure([Pos(0, 0.7, 0) * lip]) is None


def test_tight_guide_only_partway_through_rotated_slide():
    rotate = Rot(0, 0, 90)
    plate = rotate * Box(4, 10, 2)
    support = rotate * Pos(0, 0, -2) * Box(40, 10, 2)
    obstruction = rotate * Pos(8, 0, 2) * Box(2, 10, 2)
    result = slide_fit([plate], [support, obstruction], (0, 1, 0), [0, 8, 16])
    assert result[0] == "fail" and "8 mm" in result[1]
    raised = Pos(0, 0, 0.5) * obstruction
    assert slide_fit([plate], [support, raised], (0, 1, 0), [0, 8, 16], 0.25)[0] == "not_checked"


def test_sliding_case_rejects_a_sealed_base_and_pinched_lid_even_when_motion_passes(tmp_path):
    folder = shutil.copytree(Path(__file__).parents[2] / "examples/sliding_case", tmp_path / "case",
                             ignore=shutil.ignore_patterns("build", ".history", ".tcad", "__pycache__"))
    good, _ = run(folder)
    assert good.to_json()["verdict"] == "passed"
    assert next(r for r in good.requirements if r["id"] == "REQ-INSERT")["value"] == 0
    source = folder / "base/model.py"
    source.write_text(source.read_text().replace("32.4, 14", "32.4, 12.5")
                      .replace("17.4", "17.0").replace("2, 2.4,", "2, 2.0,"))
    bad, _ = run(folder)
    assert bad.to_json()["verdict"] == "failed"
    checks = {check.id: check.status for check in bad.checks}
    assert checks["motion:lid_slide"] == "pass"
    assert checks["slide_fit:lid_slide"] == "fail"
    assert next(r for r in bad.requirements if r["id"] == "REQ-INSERT")["status"] == "fail"
