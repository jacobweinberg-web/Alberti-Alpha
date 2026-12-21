"""Check independent evidence for the robot neck, including the viewer's actual poses."""

import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
from build123d import Box, Cylinder, Pos


ENGINE = Path(__file__).resolve().parents[1]


@pytest.fixture(autouse=True)
def benchmark_path(monkeypatch):
    monkeypatch.syspath_prepend(ENGINE / "benchmarks")


@pytest.fixture
def journal():
    from neck_geometry import journal

    return journal


HINGE = {"axis": (0, 0, 1), "origin_mm": (0, 0, 0)}


def test_sleeve_must_engage_the_round_band_above_the_split_fingers(journal):
    origin = (-7, 12, 11)
    hinge = {"axis": (0, 0, -1), "origin_mm": origin}
    post = Cylinder(6, 12) - Pos(Z=-3) * Box(14, 3, 8)
    sleeve = Cylinder(9, 10) - Cylinder(6.4, 12)

    def fit(z):
        return journal({"head": Pos(*origin) * post, "base": Pos(*origin) * Pos(Z=z) * sleeve}, hinge)

    passed, measurements = fit(0)
    assert passed
    assert measurements["nearest_coaxial_gap_mm"] == pytest.approx(0.4)
    assert not fit(-6)[0]


def test_hollow_post_cannot_use_its_inside_diameter_as_the_journal(journal):
    post = Cylinder(7, 6) - Cylinder(6, 8)
    sleeve = Cylinder(10, 6) - Cylinder(7.2, 8)
    assert not journal({"head": post, "base": sleeve}, HINGE)[0]


def test_outer_skirt_occupying_the_nominal_running_gap_invalidates_the_fit(journal):
    skirt = Cylinder(7.5, 8) - Cylinder(6.5, 10)
    head = Cylinder(6, 8) + Pos(Z=3) * Cylinder(9, 2) + skirt
    sleeve = Cylinder(11, 4) - Cylinder(8, 6)
    assert not journal({"head": head, "base": sleeve}, HINGE)[0]


def test_freestanding_robot_must_turn_relative_to_its_base(tmp_path):
    from robot_trial import analyze

    viewer = ENGINE.parents[1] / "packages/workbench-viewer"
    if not (shutil.which("vp") or shutil.which("node")) or not (viewer / "node_modules/three").exists():
        pytest.skip("Viewer runtime unavailable")
    design = ENGINE.parent / "examples/turning_robot"
    out = tmp_path / "results"
    subprocess.run([sys.executable, str(ENGINE / "benchmarks/design_trials.py"), str(design),
                    "--case", "robot", "--out", str(out)], check=True, timeout=120)
    row = json.loads((out / "scores.json").read_bytes())["robot"]
    assert row["engineering_verification"] is False
    assert row["checks"]["sampled_capture"] and row["checks"]["solid_stops"]
    assert row["playback"] == "sampled"
    assert (out / "robot/neck-section.png").stat().st_size > 0
    trace = json.loads((out / "robot/torque.json").read_bytes())
    hinge, = json.loads((out / "robot/report.json").read_bytes())["joints"]
    assert analyze(trace["idle"], hinge, 0)[0]
    assert analyze(trace["reversed"], hinge, -1)[0]
    run = trace["authored"]
    assert analyze(run, hinge, 1)[0]
    assert not analyze(run, hinge, -1)[0]

    # A locked joint can spin the entire robot. Preserve the head's world
    # motion, reported angle and work to catch reliance on any of those alone.
    for frame in run["frames"]:
        frame["transforms"]["base"] = frame["transforms"]["head"]
    passed, metrics, _ = analyze(run, hinge, 1)
    assert not passed
    assert metrics["peak_turn_deg"] == pytest.approx(0, abs=1e-6)
