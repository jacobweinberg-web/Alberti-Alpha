"""Single-start lead screw and a translating nut with a clearance bore."""

import math
from pathlib import Path

import yaml

from tcad import Model
from tcad.transmission_specs import ScrewSpec


def part(spec: ScrewSpec, name: str) -> Model:
    from build123d import Box, Cylinder, Face, Helix, Pos, Wire, sweep

    model = Model()
    diameter, length, lead = spec.diameter_mm, spec.length_mm, spec.lead_mm
    if name == "plate":
        model.part = Box(3 * diameter, 3 * diameter, 2)
    elif name == "nut":
        height = min(diameter, length - spec.travel_mm)
        flange = height / 3
        # The slide supplies the kinematic constraint. Do not imply a fitted female thread.
        body = Cylinder(0.85 * diameter, height)
        body += Pos(0, 0, (flange - height) / 2) * Box(2.4 * diameter, 2.4 * diameter, flange)
        body -= Cylinder(diameter / 2 + 0.5, height + 2)
        for x in (-0.9, 0.9):
            for y in (-0.9, 0.9):
                body -= Pos(x * diameter, y * diameter, 0) * Cylinder(0.12 * diameter, height + 2)
        model.part = body
    elif name == "screw":
        crest = diameter / 2
        depth = min(lead * 0.3, diameter * 0.12)
        core = crest - depth
        # Whole turns balance the radial mass and leave the thread ends inside the shaft.
        height = math.floor(length / lead - 0.8) * lead
        z = -height / 2
        path = Helix(lead, height, core, center=(0, 0, z), lefthand=spec.hand == "left")
        section = Face(Wire.make_polygon([
            (core - depth / 4, 0, z - 0.36 * lead),
            (crest, 0, z - 0.12 * lead),
            (crest, 0, z + 0.12 * lead),
            (core - depth / 4, 0, z + 0.36 * lead),
        ]))
        model.part = Cylinder(core, length) + sweep(section, path=path, is_frenet=True)
    else:
        raise ValueError(f"Unknown screw component {name}")
    return model


def validate_thread(part, spec: ScrewSpec) -> None:
    """Check both continuous crest edges in world XY, independent of starting phase."""
    radius = spec.diameter_mm / 2
    turns = math.floor(spec.length_mm / spec.lead_mm - 0.8)
    arc = turns * math.hypot(math.tau * radius, spec.lead_mm)
    crests = [edge for edge in part.edges() if math.isclose(edge.length, arc, rel_tol=1e-4)]
    if len(crests) != 2:
        raise ValueError("Screw crest length differs from the declared diameter or lead")
    for edge in crests:
        start = edge.position_at(0)
        sign = 1 if edge.position_at(1).Z > start.Z else -1
        phase = math.atan2(start.Y, start.X)
        hand = 1 if spec.hand == "right" else -1
        for step in range(4 * turns + 1):
            point = edge.position_at(step / (4 * turns))
            angle = phase + hand * sign * step * math.pi / 2
            expected = (radius * math.cos(angle), radius * math.sin(angle),
                        start.Z + sign * step * spec.lead_mm / 4)
            if math.dist(tuple(point), expected) > 1e-3:
                raise ValueError("Screw crest differs from declared axis, lead or handedness")


def write_design(spec: ScrewSpec, out: Path) -> None:
    out.mkdir()
    names = {"plate": "Base plate", "screw": "Lead screw", "nut": "Sliding nut"}
    for name, title in names.items():
        piece = out / name
        piece.mkdir()
        source = f"""from tcad.screw_cad import part
from tcad.transmission_specs import ScrewSpec

def build():
    model = part(ScrewSpec(**{spec.model_dump(exclude_none=True)!r}), {name!r})
"""
        if name == "nut":
            source += """    from build123d import Axis
    model.tag("seat", model.part.faces().sort_by(Axis.Z)[0])
"""
        source += "    return model\n"
        (piece / "model.py").write_text(source, encoding="utf8")
        subsystem = {
            "schema": "tcad/subsystem@0", "id": name, "name": title, "purpose": title,
            "source": "model.py", "material": {"name": "PLA", "density_g_cm3": 1.24},
            "risk": {"rating": 2, "why": "Moving nut can pinch against the plate"},
            "difficulty": {"rating": 3, "why": "Thread geometry and alignment require inspection"},
        }
        if name != "nut":
            z = 1 if name == "plate" else 2 + spec.length_mm / 2
            subsystem["placement"] = {"translate_mm": [0, 0, z]}
        (piece / "subsystem.yaml").write_text(yaml.safe_dump(subsystem, sort_keys=False), encoding="utf8")
    design = {
        "schema": "tcad/design@0", "id": "lead_screw", "name": "Lead screw stage",
        "purpose": "Preview single-start screw motion. The nut has a smooth clearance bore. "
                   "The anti-rotation guide, thrust bearings and thread engagement are assumed.",
        "mounted": "Base plate clamped to a bench", "subsystems": list(names),
        "transmission": spec.model_dump(exclude_none=True),
        "connections": [{
            "id": spec.coupling.joint, "put": "nut/face:seat", "onto": "plate",
            "slide": {"axis": [0, 0, 1], "range_mm": [0, spec.travel_mm]},
        }],
    }
    (out / "design.yaml").write_text(yaml.safe_dump(design, sort_keys=False), encoding="utf8")
