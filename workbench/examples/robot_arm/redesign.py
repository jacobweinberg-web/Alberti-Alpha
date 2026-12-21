"""Local arm example. Try at most four corrections and keep every build for inspection."""

import json
import shutil
import tempfile
from pathlib import Path

import yaml

from tcad.pipeline import run

SOURCE = Path(__file__).resolve().parent


def vertical_lift(folder: Path, shoulder: dict, elbow: dict, speed_mm_s: int) -> None:
    del shoulder["hinge"], elbow["hinge"]
    shoulder["slide"] = {
        "axis": [0, 0, 1],
        "range_mm": [0, 50],
        "drive": {"name": "Assumed linear actuator", "force_n": 2, "speed_mm_s": speed_mm_s},
    }
    # Raising the top 50 mm moves the face centre up 25 mm. Keep the cup's start pose.
    shoulder["offset_mm"][2] -= 25
    model = folder / "shoulder/model.py"
    source = model.read_text(encoding="utf-8")
    original = "CHEEK_WIDTH, CHEEK_THICKNESS, CHEEK_TOP = 20, 4, 62"
    if source.count(original) != 1:
        raise ValueError("Shoulder geometry changed. Review the slide travel before adapting it.")
    model.write_text(source.replace(original, original.replace("62", "112")), encoding="utf-8")
    for piece, purpose in {
        "shoulder": "Supports the ideal vertical slide over 50 mm of travel.",
        "upper_arm": "Moves vertically with the carriage and supports the rigid forearm.",
        "forearm": "Rigidly attached to the upper arm and carries the cup.",
    }.items():
        path = folder / piece / "subsystem.yaml"
        spec = yaml.safe_load(path.read_text(encoding="utf-8"))
        spec["purpose"] = purpose
        spec["difficulty"]["why"] = purpose
        path.write_text(yaml.safe_dump(spec, sort_keys=False), encoding="utf-8")


def compare() -> dict:
    output = Path(tempfile.mkdtemp(prefix="alberti-arm-"))
    attempts = []
    reference = None
    physics = None
    selected = None
    slides = {"vertical": 110, "slide_140": 140, "slide_160": 160}
    for name in ("original", "stronger", *slides):
        folder = output / name
        folder.mkdir()
        for piece in ("base", "shoulder", "upper_arm", "forearm", "cup"):
            shutil.copytree(SOURCE / piece, folder / piece, ignore=shutil.ignore_patterns("__pycache__"))
        design = yaml.safe_load((SOURCE / "design.yaml").read_text(encoding="utf-8"))
        joints = {c["id"]: c for c in design["connections"]}
        if name == "stronger":
            joints["shoulder"]["hinge"]["drive"].update(name="SG90 micro servo", torque_n_mm=176)
        elif name in slides:
            vertical_lift(folder, joints["shoulder"], joints["elbow"], slides[name])
        (folder / "design.yaml").write_text(yaml.safe_dump(design, sort_keys=False), encoding="utf-8")
        report, _ = run(folder, expect_requirements=reference, expect_physics=physics)
        reference = report.requirements_sha256
        physics = report.physics_sha256
        verdict = report.to_json()["verdict"]
        requirements = {row["id"]: row for row in report.requirements}
        hold = requirements["REQ-HOLD"]
        attempts.append({
            "candidate": name, "verdict": verdict, "lift": requirements["REQ-LIFT"]["detail"],
            "hold": hold["detail"], "open": report.open,
            "failures": [row.id for row in report.checks if row.status == "fail"]
                        + [key for key, row in requirements.items() if row["status"] == "fail"],
        })
        if verdict == "passed":
            selected = name
            break
        if hold["status"] == "not_checked":
            break
        if name == "original" and "drive:shoulder" not in attempts[-1]["failures"]:
            break
        if name == "stronger" and hold["status"] != "fail":
            break
        if name in slides and requirements["REQ-LIFT"]["status"] != "fail":
            break
    result = {"output": str(output), "physics_sha256": physics, "requirements_sha256": reference, "attempts": attempts, "selected": selected}
    (output / "comparison.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    return result


if __name__ == "__main__":
    comparison = compare()
    print(json.dumps(comparison, indent=2))
    raise SystemExit(0 if comparison["selected"] else 1)
