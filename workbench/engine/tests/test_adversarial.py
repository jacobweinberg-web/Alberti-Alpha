import json
import sys
from pathlib import Path

import pytest

from tcad import adversarial


@pytest.mark.parametrize("family", adversarial.FAMILIES)
def test_control_and_fault_have_distinct_verdicts(family):
    # Index 2 crosses between the quarter-step motion probes.
    row = adversarial.trial(family, 2, 42)
    assert row["outcome"] == "flagged", row
    assert row["control"]["status"] == "pass"
    assert row["defect"]["status"] == ("not_checked" if family in ("access", "written_width") else "fail")


def test_unrelated_rejections_and_errors_do_not_count_as_detections(monkeypatch):
    def broken(family, index, seed, defect):
        if index == 1 and defect:
            raise RuntimeError("kernel failed")
        return "fail", "unrelated", {}

    monkeypatch.setattr(adversarial, "evaluate", broken)
    result = adversarial.run(42, ["mount"], range(2))
    assert result["summary"]["outcomes"] == {"control_rejected": 1, "error": 1}
    assert result["summary"]["flagged_fraction"] == 0


def test_gate_reports_the_false_pass_and_exits_nonzero(monkeypatch, tmp_path):
    def missed(family, index, seed, defect):
        return "pass", "unexpectedly clear", {"defect": defect}

    path = tmp_path / "evidence.json"
    monkeypatch.setattr(adversarial, "evaluate", missed)
    monkeypatch.setattr(sys, "argv", ["tcad.adversarial", "--count", "1", "--out", str(path)])
    assert adversarial.main() == 1
    report = json.loads(path.read_bytes())
    assert set(report["families"]) == {
        "written_width", "hinge_units", "loaded_speed", "diameter", "depth", "floor", "shaft_fit", "paired_motion", "support", "mount", "access",
        "installed_hardware", "slide_crossing", "hinge_crossing", "slide_speed", "hinge_hold", "axial_stress", "axial_displacement", "restraint",
    }
    assert report["summary"]["outcomes"] == {"false_pass": len(adversarial.FAMILIES)}
    assert report["summary"]["controls_passed"] == len(adversarial.FAMILIES)
    assert report["versions"]["viewer/physics.ts"] != "unavailable"
    assert report["versions"]["solid.py"] != "unavailable"
    assert len(report["regression_candidates"]) == len(adversarial.FAMILIES)


def test_discovery_seed_can_be_replayed(monkeypatch, tmp_path):
    path = tmp_path / "discovery.json"
    monkeypatch.setattr(adversarial.secrets, "randbits", lambda bits: 12345)
    monkeypatch.setattr(sys, "argv", ["tcad.adversarial", "--discover", "--family", "mount",
                                     "--index", "1", "--out", str(path)])
    assert adversarial.main() == 0
    report = json.loads(path.read_bytes())
    assert report["seed"] == 12345
    assert report["cases"] == [adversarial.trial("mount", 1, report["seed"])]


def _same_inputs(actual, expected):
    # Preserve the witness geometry even if generation changes in a later revision.
    if isinstance(expected, dict):
        assert actual.keys() == expected.keys()
        for key, value in expected.items():
            _same_inputs(actual[key], value)
    elif isinstance(expected, list):
        for a, b in zip(actual, expected, strict=True):
            _same_inputs(a, b)
    elif isinstance(expected, float):
        assert actual == pytest.approx(expected, rel=1e-8, abs=1e-9)
    else:
        assert actual == expected


@pytest.mark.parametrize("case", json.loads(Path(__file__).with_name("adversarial_regressions.json").read_bytes()),
                         ids=lambda c: f"{c['family']}-{c['seed']}-{c['index']}")
def test_retained_defects(case):
    row = adversarial.trial(case["family"], case["index"], case["seed"])
    assert row["outcome"] == "flagged", row
    for side in ("control", "defect"):
        _same_inputs(row[side]["parameters"], case[side])
