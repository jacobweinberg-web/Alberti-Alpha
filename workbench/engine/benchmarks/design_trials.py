"""Rebuild trusted trial designs on one engine and probe the solids against a fixed brief."""

import argparse
import json
import shutil
from functools import partial
from itertools import product
from math import cos, radians, sin
from pathlib import Path

from build123d import Compound, Plane, section
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN, TopAbs_OUT

from tcad.completion import isolated_trials
from tcad.pipeline import run
from tcad.visual_review import review_build

from robot_trial import check_robot

BRIEFS = json.loads(Path(__file__).with_suffix(".json").read_text(encoding="utf-8"))
PARTS = {"robot": {"head", "base"}, "enclosure": {"case"}, "mixer": {"knob"}, "winch": {"drum"}}


def check_shape(name, built, report):
    parts = {key: item.placed() for key, item in built.items()}
    if set(parts) != PARTS[name] or not all(
        part is not None and part.is_valid and len(part.solids()) == 1 and part.volume > 0
        for part in parts.values()
    ):
        return {"valid_named_solids": False}, {}
    checks = {"valid_named_solids": True}
    box = Compound(list(parts.values())).bounding_box()
    sizes = tuple(box.size)
    measurements = {"span_mm": sizes}
    limits = {"robot": (76, 64, 80), "mixer": (42, 42, 28), "enclosure": (70, 46, 24), "winch": (46, 40, 40)}
    exact = name in ("enclosure", "winch")
    checks["size"] = all((abs(a - b) if exact else a - b) < 1e-5 for a, b in zip(sizes, limits[name], strict=True))
    if name == "robot":
        return checks, measurements

    part = next(iter(parts.values()))
    classifier = BRepClass3d_SolidClassifier(part.solids()[0].wrapped)
    cx, cy, cz = box.center()

    def probe(x, y, z, solid):
        classifier.Perform(gp_Pnt(cx + x, cy + y, cz + z), 1e-7)
        return classifier.State() == (TopAbs_IN if solid else TopAbs_OUT)

    angles = [radians(i) for i in range(0, 360, 30)]
    bottom = -sizes[2] / 2
    if name == "mixer":
        # A projecting pointer can shift the whole bounding box. Reference the skirt independently
        # of both the pointer and the socket so an offset socket still fails.
        skirt = section(part, section_by=Plane.XY.offset(box.min.Z + 1.5))
        cx, cy, _ = skirt.bounding_box().center()
        measurements["skirt_axis_xy_mm"] = [cx, cy]
        checks["socket"] = all(probe(r * cos(a), r * sin(a), bottom + z, r > 3.2)
                               for a, z, r in product(angles, (0.3, 7.5, 14.98), (0, 3.18, 3.22)))
        checks["roof"] = all(probe(r * cos(a), r * sin(a), bottom + z, True)
                             for a, z, r in product(angles, (15.02, 16, 16.98), (0, 3)))
    if name == "enclosure":
        checks["mounts"] = all(probe(x + r * cos(a), y + r * sin(a), bottom + z, r > 1.7)
                               for x, y, a, r, z in product((-26, 26), (-15, 15), angles, (0, 1.68, 1.72), (.2, 1.5, 2.8)))
        checks["floor_and_open_top"] = all(probe(0, 0, bottom + z, z < 3) for z in (.02, 2.98, 3.02, 12, 23.98))
        checks["front_port"] = all(probe(x, y, bottom + z, False)
                                   for x, y, z in product((-6.98, 0, 6.98), (-22.5, -21.5, -20, -18), (6.02, 10, 13.98)))
        checks["port_edges"] = all(any(probe(x, y, bottom + z, True) for y in (-22.5, -21.5, -20))
                                   for x, z in ((-7.02, 10), (7.02, 10), (0, 5.98), (0, 14.02)))
    if name == "winch":
        checks["bore"] = all(probe(x, r * cos(a), r * sin(a), r > 4.2)
                             for x, a, r in product(range(-22, 23, 2), angles, (0, 4.18, 4.22)))
        checks["barrel"] = all(probe(x, r * cos(a), r * sin(a), r < 11)
                               for x, a, r in product((-17, 0, 17), angles, (10.98, 11.02)))
        checks["flanges"] = all(probe(side * x, 18.8 * cos(a), 18.8 * sin(a), x > 19)
                                for side, x, a in product((-1, 1), (18.98, 19.02, 22.5), angles))
        # Count inner contours away from bevels, subtracting the shaft bore.
        counts = [sum(len(face.inner_wires()) for face in section(part, section_by=Plane.YZ.offset(cx + x)).faces()) - 1
                  for x in (-22.5, -21, -19.5, 19.5, 21, 22.5)]
        measurements["lightening_contours"] = counts
        checks["flange_sections"] = min(counts) >= 6
    return checks, measurements


def score(name, seed, results):
    built = {}
    report, tree = run(seed, on_built=built.update)
    data = report.to_json()
    checks, measurements = check_shape(name, built, data)
    shutil.copyfile(seed / "build/report.json", results / "report.json")
    visual = review_build(tree, data)
    for view in visual["views"]:
        shutil.copyfile(Path(visual["folder"]) / view, results / view)
    shutil.copyfile(seed / "build/model.glb", results / "model.glb")
    if name == "robot" and checks["valid_named_solids"]:
        robot_checks, readings = check_robot(tree, built, data, visual, results)
        checks.update(robot_checks)
        measurements.update(readings)
    return dict(brief=BRIEFS[name], checks=checks, measurements=measurements, verdict=data["verdict"],
                review=visual["status"], playback=visual["playback"], playback_error=visual.get("error"),
                source_sha256=data["source_sha256"],
                physics_sha256=data["physics_sha256"], engineering_verification=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("designs", type=Path, help="trusted directory with robot, mixer, enclosure and winch folders")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--case", choices=BRIEFS, help="score one design folder against the named brief")
    args = parser.parse_args()
    sources = {args.case: args.designs} if args.case else {name: args.designs / name for name in BRIEFS}
    if any(args.out.resolve().is_relative_to(source.resolve()) for source in sources.values()):
        parser.error("Choose a new output folder outside the input directory")
    args.out.mkdir(parents=True, exist_ok=False)
    rows = {}
    for name, source in sources.items():
        try:
            row = isolated_trials(source, args.out / name, partial(score, name))
        except Exception as exc:
            row = {"error": f"{type(exc).__name__}: {exc}", "engineering_verification": False}
        rows[name] = row
        print(name, row.get("error") or row["checks"], flush=True)
    (args.out / "scores.json").write_text(json.dumps(rows, indent=2, allow_nan=False), encoding="utf-8")
    return int(any("error" in row or not all(row["checks"].values()) for row in rows.values()))


if __name__ == "__main__":
    raise SystemExit(main())
