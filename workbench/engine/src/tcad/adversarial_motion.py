"""Paired slides and balance cases derived from the motion and support regression fixtures."""

from pathlib import Path
from random import Random

from build123d import Box, Pos

from tcad import Model
from tcad.pipeline import Built, Joint, Report, _check_stand, _paired_motion, _sweep
from tcad.schema import Connection, Design, DesignTree, Material, Slide, Subsystem, SubsystemNode

FAMILIES = ("paired_motion", "support", "slide_crossing")


def _block(name, dimensions, center):
    spec = Subsystem(schema="tcad/subsystem@0", id=name, name=name,
                     material=Material(name="PLA", density_g_cm3=1.24))
    return Built(SubsystemNode(spec=spec, directory=Path(name)), world=Pos(*center), part=Box(*dimensions))


def _slide(name, axis, travel, *pieces):
    return Joint(name, "slide", pieces[0], list(pieces), (0, 0, 0), axis, 0, travel, 0,
                 None, None, None, [])


def _motion(index, rng, defect):
    side = rng.randint(2, 6)
    stroke = side * rng.randint(12, 18)
    z = 0 if defect else side * 1.25
    layout = ("opposed", "nested_xy", "crossing")[index % 3]
    # Both centers coincide in XY at these independent strokes. Neither joint
    # reaches the other body with its partner at rest. Controls clear in Z.
    a = b = stroke
    if layout == "crossing":
        a = stroke * rng.uniform(0.61, 0.64)
        b = stroke * rng.uniform(0.86, 0.89)
    cube = (side,) * 3
    built = {"tool": _block("tool", cube, (-a, 0, 0))}
    first = _slide("feed", (1, 0, 0), stroke, "tool")
    if layout == "nested_xy":
        built["tool"].world = Pos(-a, -b, 0)
        built["carriage"] = _block("carriage", cube, (-a, -b - side, 0))
        built["stop"] = _block("stop", cube, (0, 0, z))
        first = _slide("feed", (1, 0, 0), stroke, "carriage", "tool")
        second = _slide("cross", (0, 1, 0), stroke, "tool")
    elif layout == "opposed":
        built["jaw"] = _block("jaw", cube, (b, 0, z))
        second = _slide("return", (-1, 0, 0), stroke, "jaw")
    else:
        built["jaw"] = _block("jaw", cube, (0, -b, z))
        second = _slide("cross", (0, 1, 0), stroke, "jaw")
    result = _paired_motion(first, second, built)
    return result.status, result.detail, {
        "layout": layout, "side_mm": side, "stroke_mm": stroke,
        "xy_coincidence_mm": [a, b], "z_separation_mm": z,
    }


def _slide_crossing(index, rng, defect):
    # Tool and stop coincide at the witness stroke. The control clears in Z.
    size = rng.uniform(1, 3)
    travel = rng.uniform(65, 100) * size
    witness = travel * (rng.randrange(20) + rng.uniform(0.37, 0.63)) / 20
    direction = (-1 if index % 2 else 1)
    z = 0 if defect else size * 1.3
    built = {"tool": _block("tool", (size,) * 3, (0, 0, 0)),
             "stop": _block("stop", (size,) * 3, (direction * witness, 0, z))}
    for piece in built.values():
        model = Model()
        model.part = piece.part
        piece.entities, _ = model.resolve(piece.id)
    joint = _slide("feed", (direction, 0, 0), travel, "tool")
    result = _sweep(joint, built, {}, {})[0]
    return result.status, result.detail, {
        "travel_mm": travel, "direction": direction, "side_mm": size,
        "witness_mm": witness, "z_separation_mm": z,
    }


def _support(index, rng, defect):
    width = rng.randint(20, 80)
    depth = rng.randint(8, 30)
    height = rng.randint(2, 8)
    direction = rng.choice((-1, 1))
    # The slide transmits the overturning moment. Its carriage contributes
    # 2/3 of total mass. A loose block tips first at its own contact edge.
    moving = index % 2 == 0
    margin = width * rng.uniform(0.01, 0.12)
    travel = width * (0.75 if moving else 0.5) + (margin if defect else -margin)
    start = 0 if moving else direction * travel
    built = {
        "base": _block("base", (width, depth, height), (0, 0, height / 2)),
        "load": _block("load", (width, depth, 2 * height), (start, 0, 2 * height)),
    }
    axis = (direction, 0, 0)
    links = [Connection(id="feed", put="load", onto="base",
                        slide=Slide(axis=axis, range_mm=(0, travel)))] if moving else []
    spec = Design(schema="tcad/design@0", id="stand", name="Sliding load", subsystems=list(built),
                  connections=links)
    tree = DesignTree(spec=spec, root=Path("."), subsystems=[item.node for item in built.values()])
    joints = [_slide("feed", axis, travel, "load")] if moving else []
    report = Report(spec.id)
    _check_stand(tree, built, joints, report)
    result = next(check for check in report.checks if check.id == "stand")
    return result.status, result.detail, {
        "layout": "sliding" if moving else "static", "base_mm": [width, depth, height],
        "load_offset_mm": direction * travel, "analytic_margin_mm": width / 2 - (2 * travel / 3 if moving else travel),
    }


def evaluate(family: str, index: int, seed: int, defect: bool) -> tuple[str, str, dict]:
    rng = Random(f"{family}/{seed}/{index}")
    if family == "paired_motion":
        return _motion(index, rng, defect)
    if family == "slide_crossing":
        return _slide_crossing(index, rng, defect)
    if family == "support":
        return _support(index, rng, defect)
    raise ValueError(f"Unknown motion family {family}")
