"""Paired approval probes with the same requested limit and one changed declaration."""

from pathlib import Path
from random import Random

from pydantic import ValidationError

from tcad.coverage import coverage
from tcad.pipeline import Report, _running_work
from tcad.schema import Connection, Design, DesignTree

FAMILIES = ("written_width", "hinge_units", "loaded_speed")


def evaluate(family, index, seed, defect):
    rng = Random(f"{family}/{seed}/{index}")
    if family == "written_width":
        limit = rng.randint(25, 100)
        purpose = (f"Must be less than {limit} mm wide", f"Width ≤ {limit} mm",
                   f"Width < {limit} mm", f"Maximum width: {limit} mm")[index % 4]
        width = limit + (8 if defect else -3)
        budget = limit + (15 if defect else -1)
        spec = Design.model_validate({
            "schema": "tcad/design@0", "id": "box", "name": "Box", "purpose": purpose,
            "budgets": {"envelope_mm": [budget, 30, 10]}, "subsystems": ["body"],
        })
        tree = DesignTree(spec=spec, root=Path.cwd(), subsystems=[])
        report = Report("box", budgets=[{"subject": "box", "metric": "envelope_x_mm",
                                         "status": "pass", "value": width}])
        gaps = coverage(tree, report)["unresolved_limits"]
        return ("not_checked" if gaps else "pass", "; ".join(gaps) or "Width covered",
                {"purpose": purpose, "width_mm": width, "budget_mm": budget})
    if family not in ("hinge_units", "loaded_speed"):
        raise ValueError(family)
    free = rng.randint(200, 900)
    work = {"against": "fixture", "basis": "synthetic control", "measured": True}
    if family == "hinge_units" and defect:
        work.update(force_n=10, speed_mm_s=free / 4)
    else:
        work.update(torque_n_mm=10, speed_deg_s=free if defect else free / 4)
    try:
        connection = Connection.model_validate({
            "id": "shaft", "put": "arm", "onto": "base",
            "hinge": {"at_mm": [0, 0, 0], "axis": [0, 0, 1], "range_deg": [0, 90],
                      "drive": {"name": "test", "torque_n_mm": 120, "speed_deg_s": free},
                      "working": work},
        })
    except ValidationError as error:
        if family != "hinge_units" or not defect or "working load" not in str(error):
            raise
        return "fail", str(error), work
    status, detail, _ = _running_work(connection, gravity=0, rated=60)
    return status, detail, work
