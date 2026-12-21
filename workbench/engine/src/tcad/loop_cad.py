"""Open belt and roller chain layouts. The continuous loop is a static path proxy."""

import math
from pathlib import Path

import yaml

from tcad import Model
from tcad.transmission_specs import BeltSpec, ChainSpec

Loop = BeltSpec | ChainSpec


def shaft_radii(spec: Loop, index: int) -> tuple[float, float]:
    r = spec.radii_mm[index]
    if isinstance(spec, BeltSpec):
        return r - spec.thickness_mm / 2, r + spec.thickness_mm / 2
    return r - 0.30 * spec.pitch_mm, r + 0.20 * spec.pitch_mm


def _sprocket(root, tip, teeth, width):
    from build123d import Edge, Face, Pos, Wire, extrude

    # Tooth envelopes for layout only. No roller seat or cutter profile is implied.
    step = math.tau / teeth

    def point(radius, tooth):
        return (radius * math.cos(step * tooth), radius * math.sin(step * tooth), 0)

    edges = []
    for i in range(teeth):
        edges.extend([
            Edge.make_line(point(root, i - 0.29), point(tip, i - 0.11)),
            Edge.make_three_point_arc(point(tip, i - 0.11), point(tip, i), point(tip, i + 0.11)),
            Edge.make_line(point(tip, i + 0.11), point(root, i + 0.29)),
            Edge.make_three_point_arc(point(root, i + 0.29), point(root, i + 0.5), point(root, i + 0.71)),
        ])
    return Pos(0, 0, -width / 2) * extrude(Face(Wire(edges)), amount=width)


def _wheel(spec, index):
    from build123d import Cylinder, Pos

    root, tip = shaft_radii(spec, index)
    width = spec.face_mm
    bore = spec.bore_mm / 2
    if isinstance(spec, BeltSpec):
        blank = Cylinder(root, width)
        for sign in (-1, 1):
            blank += Pos(0, 0, sign * width * 0.45) * Cylinder(tip, width / 10)
    else:
        teeth = (spec.driver_teeth, spec.driven_teeth)[index]
        blank = _sprocket(root, tip, teeth, width)
    blank -= Cylinder(bore, width + 2)
    # Balanced windows make shaft rotation visible without shifting the mass centre.
    window = min(root * 0.15, (root - bore) / 4)
    if window >= 0.5:
        for i in range(5):
            a = i * math.tau / 5
            r = (root + bore) / 2
            blank -= Pos(r * math.cos(a), r * math.sin(a), 0) * Cylinder(window, width + 2)
    return blank


def _path(spec, offset):
    from build123d import Edge, Wire

    left, right = spec.radii_mm
    half = spec.center_mm / 2
    # Both parallel offsets use the same external tangent normals.
    nx = (left - right) / spec.center_mm
    ny = math.sqrt(1 - nx * nx)
    a, b = left + offset, right + offset
    lt, lb = [(-half + nx * a, side * ny * a, 0) for side in (1, -1)]
    rt, rb = [(half + nx * b, side * ny * b, 0) for side in (1, -1)]
    return Wire([
        Edge.make_line(lb, rb),
        Edge.make_three_point_arc(rb, (half + b, 0, 0), rt),
        Edge.make_line(rt, lt),
        Edge.make_three_point_arc(lt, (-half - a, 0, 0), lb),
    ])


def _loop(spec):
    from build123d import Face, Plane, Pos, Wire, extrude

    belt = isinstance(spec, BeltSpec)
    half = spec.thickness_mm / 2 if belt else spec.pitch_mm * 0.30
    holes = [_path(spec, -half)]
    if not belt:
        # The smooth pitch curve differs from a polygon of rigid links. These
        # perforations illustrate the count, not the exact roller locations.
        pitch = _path(spec, 0)
        for i in range(spec.links):
            center = pitch.position_at(i / spec.links)
            holes.append(Wire.make_circle(spec.pitch_mm * 0.12, Plane(origin=center)))
    section = Face(_path(spec, half), holes)
    height = spec.face_mm * (0.74 if belt else 0.2)
    z = -height / 2 if belt else spec.face_mm / 2
    return Pos(0, 0, z) * extrude(section, amount=height)


def part(spec: Loop, name: str) -> Model:
    from build123d import Box, Cylinder, Pos

    model = Model()
    if name == "plate":
        margin = max(shaft_radii(spec, i)[1] for i in range(2)) + 3
        model.part = Box(spec.center_mm + 2 * margin, 2 * margin, 2)
        for x in (-spec.center_mm / 2, spec.center_mm / 2):
            model.part -= Pos(x, 0, 0) * Cylinder(spec.bore_mm / 2, 4)
    elif name == spec.kind:
        model.part = _loop(spec)
    else:
        model.part = _wheel(spec, ("driver", "driven").index(name))
    return model


def write_design(spec: Loop, out: Path) -> None:
    if spec.coupling:
        raise ValueError("Generate the loop first, then add the output hinge and coupling together")
    out.mkdir()
    z = spec.face_mm / 2 + 2
    positions = {"plate": (0, 0, 1), "driver": (-spec.center_mm / 2, 0, z),
                 "driven": (spec.center_mm / 2, 0, z), spec.kind: (0, 0, z)}
    inputs = spec.model_dump(exclude_none=True)
    cls = type(spec).__name__
    wheel = "pulley" if isinstance(spec, BeltSpec) else "sprocket"
    for name, xyz in positions.items():
        folder = out / name
        folder.mkdir()
        source = f"""from tcad.loop_cad import part
from tcad.transmission_specs import {cls}


def build():
    return part({cls}(**{inputs!r}), {name!r})
"""
        (folder / "model.py").write_text(source, encoding="utf8")
        title = {"plate": "Layout plate", spec.kind: f"{spec.kind.title()} path proxy",
                 "driver": f"Input {wheel}", "driven": f"Output {wheel}"}[name]
        data = {"schema": "tcad/subsystem@0", "id": name, "name": title, "purpose": title,
                "source": "model.py", "material": {"name": "PLA", "density_g_cm3": 1.24},
                "placement": {"translate_mm": list(xyz)},
                "risk": {"rating": 2, "why": "Moving shafts and pinch points"},
                "difficulty": {"rating": 3, "why": "Inspect shaft alignment and clearances"}}
        (folder / "subsystem.yaml").write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf8")
    design = {"schema": "tcad/design@0", "id": spec.kind + "_drive",
              "name": spec.kind.title() + " drive",
              "purpose": "Inspect the drive layout. The static loop illustrates routing only.",
              "subsystems": list(positions), "transmission": inputs}
    (out / "design.yaml").write_text(yaml.safe_dump(design, sort_keys=False), encoding="utf8")
