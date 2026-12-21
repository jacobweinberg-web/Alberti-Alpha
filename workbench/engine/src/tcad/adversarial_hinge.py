"""A rotating arm crosses a small stop between ordinary hinge samples."""

from math import cos, radians, sin
from random import Random

from build123d import Rot

from tcad import Model
from tcad.adversarial_motion import _block
from tcad.pipeline import Joint, _sweep

FAMILIES = ("hinge_crossing",)


def evaluate(family: str, index: int, seed: int, defect: bool) -> tuple[str, str, dict]:
    if family not in FAMILIES:
        raise ValueError(f"Unknown hinge family {family}")

    rng = Random(f"{family}/{seed}/{index}")
    length = rng.randint(120, 210)
    radius = 0.88 * length
    sign = -1 if index % 2 else 1
    angle = sign * (rng.randrange(20) + rng.uniform(0.36, 0.64)) * 6
    limits = (-120, 0) if sign < 0 else (0, 120)
    z = 0 if defect else 5
    arm = _block("arm", (length, 2, 4), (length / 2, 0, 0))
    stop = _block("stop", (2, 2, 2), (radius * cos(radians(angle)), radius * sin(radians(angle)), z))
    # At the witness angle the stop center lies on the arm centerline.
    # The faulty pair shares at least the inscribed 1 mm sphere. The control
    # has a 2 mm axial gap throughout the stroke, independent of rotation.
    common = (Rot(0, 0, angle) * arm.placed()) & stop.placed()
    volume = common.volume if common is not None else 0.0
    if (defect and volume < 4) or (not defect and volume > 0):
        raise ValueError("Invalid hinge collision witness")

    for piece in (arm, stop):
        model = Model()
        model.part = piece.part
        piece.entities, _ = model.resolve(piece.id)
    joint = Joint("turn", "hinge", "arm", ["arm"], (0, 0, 0), (0, 0, 1),
                  *limits, 0, None, None, None, [])
    result = next(check for check in _sweep(joint, {"arm": arm, "stop": stop}, {}, {})
                  if check.kind == "motion")
    return result.status, result.detail, {
        "length_mm": length, "stop_radius_mm": radius, "stop_height_mm": z,
        "range_deg": list(limits), "witness_deg": angle, "witness_volume_mm3": volume,
    }
