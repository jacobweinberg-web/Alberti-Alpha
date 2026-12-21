"""Exercise the installed Python engine and the checkout's Rapier worker together."""

import hashlib
import json
import shutil
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory

from tcad.cli import main


def build(root: Path, name: str, expected: int) -> tuple[dict, str]:
    design = shutil.copytree(
        Path(__file__).resolve().parents[1] / "examples" / name,
        root / name,
        ignore=shutil.ignore_patterns("build", ".tcad", ".history", "__pycache__"),
    )
    with redirect_stdout(StringIO()) as output:
        code = main(["build", str(design), "--json"])
    if code != expected:
        raise SystemExit(f"{name} build exited {code}, expected {expected}\n{output.getvalue()}")
    report = json.loads(output.getvalue())
    model = (design / "build/model.glb").read_bytes()
    if model[:4] != b"glTF":
        raise SystemExit(f"{name} produced no GLB model")
    print(f"{name}: {report['verdict']}")
    return report, hashlib.sha256(model).hexdigest()


def smoke() -> None:
    with TemporaryDirectory(prefix="tcad-smoke-") as temp:
        root = Path(temp)
        bracket, _ = build(root, "plate_bracket", 0)
        if not any(r["id"] == "REQ-MASS" and r["status"] == "pass" for r in bracket["requirements"]):
            raise SystemExit("Bracket mass check did not pass")

        # The stock shoulder is deliberately underpowered. Failure alone cannot prove the worker ran.
        arm, digest = build(root, "robot_arm", 1)
        rows = {r["id"]: r for r in arm["requirements"]}
        for key in ("REQ-LIFT", "REQ-HOLD"):
            row = rows[key]
            for trial in (row, row.get("refinement", {})):
                if (trial.get("solver", {}).get("name") != "rapier3d-compat"
                        or trial.get("model_sha256") != digest or trial.get("steps_run", 0) <= 0
                        or trial.get("status") != "fail"):
                    raise SystemExit(f"{key} missing expected Rapier failure: {trial.get('detail', row['detail'])}")
            if row["refinement"]["step_hz"] != 2 * row["step_hz"]:
                raise SystemExit(f"{key} refinement did not double the sampling rate")
            print(f"{key}: Rapier {row['solver']['version']} at {row['step_hz']} and {row['refinement']['step_hz']} Hz")


if __name__ == "__main__":
    smoke()
