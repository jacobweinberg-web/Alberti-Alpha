"""Predict one swing from trusted TCAD geometry before observing any motion."""
import argparse
import json
import math
from dataclasses import asdict
from functools import cache
from pathlib import Path
import shutil
import subprocess

from alberti_physics.support import from_design, from_solids
from alberti_physics.variation import analyze
from tcad.schema import SchemaError

BLOCK = Path(__file__).with_name("weighted_block")


def _limits(path):
    def unique(pairs):
        if len(dict(pairs)) != len(pairs):
            raise ValueError("Duplicate variation input")
        return dict(pairs)

    with path.open("rb") as stream:
        data = stream.read(4097)
    if len(data) > 4096:
        raise ValueError("Expected a variation file of at most 4096 bytes")
    limits = json.loads(data, object_pairs_hook=unique)
    if not isinstance(limits, dict):
        raise ValueError("Expected a JSON object of variation limits")
    unknown = limits.keys() - {"com_y_mm", "negative_setback_mm", "positive_setback_mm",
                               "height_mm", "gyration_mm", "angle_deg"}
    if unknown:
        raise ValueError(f"Unknown variation input {min(unknown)!r}")
    return limits


def predict(design, angle_deg, limits=None, *, static_friction=None):
    if type(angle_deg) not in (int, float) or not 0 < abs(angle_deg) < 90:
        raise ValueError("Expected a nonzero signed release below 90 degrees")
    angle = math.radians(angle_deg)
    body, source = from_design(design)
    prediction = body.swing(angle) if static_friction is None else body.swing(angle, static_friction=static_friction)
    for side in ("first", "opposite"):
        prediction[f"{side}_barrier_deg"] = math.degrees(prediction[f"{side}_barrier_rad"])
    if prediction["status"] == "no_transfer":
        prediction["reason"] = "Unsupported impact. Angular momentum cannot carry rotation onto the other edge."
    if prediction["status"] == "loss_of_support":
        prediction["reason"] = "The floor reaction before impact cannot establish continued contact."
    result = dict(status="experimental", engineering_verification=False, source=source,
                  assumptions="Rigid bonds, uniform density per solid, level floor, sticking X edges, "
                              "release at rest and instantaneous plastic impact.",
                  support=asdict(body), angle_deg=angle_deg, gravity_m_s2=9.81, prediction=prediction)
    if limits is not None:
        result["variation"] = analyze(body, angle, **limits)
    return result


def limestone():
    """Negative control. No as-built geometry or motion-derived support estimates."""
    from build123d import Box
    from compare_arms import load_table, unique
    from compare_rocking import CSV_SHA256, observations, summarize

    @cache
    def block(length_mm, width_mm, height_mm, mass_kg):
        solid = Box(length_mm, width_mm, height_mm)
        return from_solids([(solid, 1e6*mass_kg/solid.volume)])

    trials = observations()
    arcs = load_table(None)
    for row in trials:
        # Only the raw digest is needed to identify repeat recordings.
        row["raw_sha256"] = arcs[row["test"], 1, 0]["raw_sha256"]
        initial = row["initial"]
        body = block(initial["length_mm"], initial["width_mm"], initial["height_mm"], initial["mass_kg"])
        result = body.swing(row["signed_peaks_rad"][0])
        if result["status"] == "complete":
            result["signed_peak_deg"] = result["peak_deg"]
            result["peak_deg"] = abs(result["peak_deg"])
            result["peak_error_deg"] = result["peak_deg"] - row["measured"]["peak_deg"]
            result["duration_error_ms"] = 1000 * (result["duration_s"] - row["measured"]["duration_s"])
        row["nominal"] = result

    def summary(rows):
        return dict(records=len(rows), measured_growth=sum(r["measured"]["opposite_peak_larger"] for r in rows),
                    **summarize(rows, "nominal"))

    return dict(status="experimental", engineering_verification=False,
                source="https://doi.org/10.60756/uminho-jh25", csv_lf_sha256=CSV_SHA256,
                scope="Uniform CAD boxes at published nominal dimensions. Starting at the first measured peak.",
                all_records=summary(trials), distinct=summary(unique(trials)), trials=trials)


def shared_comparison(result, pair_friction):
    # Only the bonded rectangular example has the shape and tensor assumed
    # by this proxy. A negative release mirrors Y in the symmetric box.
    if not math.isfinite(pair_friction) or pair_friction < 0:
        raise ValueError("Expected finite nonnegative pair friction")
    body = result["support"]
    angle = result["angle_deg"]
    arms = [-1000*body["negative_arm_m"], 1000*body["positive_arm_m"]]
    if angle < 0:
        arms.reverse()
    offset = (arms[0] - arms[1])/2
    length, width, height = 80, 50, 250
    moments = [body["inertia_per_kg_m2"]*1e6,
               (length**2 + height**2)/12,
               (length**2 + width**2)/12 - offset**2]
    release = dict(length_mm=length, width_mm=width, height_mm=height,
                   mass_kg=body["mass_kg"], angle_rad=math.radians(abs(angle)),
                   contact_arms_mm=arms, com_height_mm=1000*body["height_m"],
                   specific_inertia_mm2=moments, pair_friction=pair_friction)
    vp = shutil.which("vp")
    command = [vp, "exec", "node"] if vp else ["node"]
    try:
        output = subprocess.check_output(
            [*command, "packages/workbench-viewer/src/rockingBench.ts"],
            cwd=Path(__file__).resolve().parents[3],
            input=json.dumps([release], allow_nan=False).encode(), timeout=90,
            stderr=subprocess.PIPE)
    except subprocess.CalledProcessError as error:
        raise ValueError(error.stderr.decode(errors="replace").strip()[:800]) from error
    except subprocess.TimeoutExpired as error:
        raise ValueError("Shared rocking comparison timed out") from error
    solver = json.loads(output)
    traces, = solver.pop("predictions")
    rates = {}
    for hz, trace in traces.items():
        peak = min(trace)
        entry = dict(status="incomplete")
        if abs(trace[-1]) >= math.pi/2:
            entry["status"] = "overturned"
        elif peak < 0 <= trace[-1]:
            entry = dict(status="complete", peak_deg=math.copysign(math.degrees(-peak), -angle),
                         duration_s=trace.index(peak)/int(hz))
        rates[hz] = entry
    return dict(scope="Weighted-block rectangular proxy with CAD mass properties. Nominal geometry only.",
                release=release, solver=solver, rates=rates)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--limestone", action="store_true", help="Check nominal boxes against BED 92")
    parser.add_argument("--design", type=Path,
                        help="Trusted TCAD folder. Executes its Python sources in a temporary copy.")
    parser.add_argument("--angle-deg", type=float, help="Signed X release angle (default +2)")
    parser.add_argument("--variation", type=Path, help="JSON file of signed low/high offsets")
    parser.add_argument("--rapier-friction", type=float,
                        help="Compare the default weighted block in Rapier at the given pair friction")
    args = parser.parse_args()
    try:
        if args.limestone:
            if args.design or args.angle_deg is not None or args.variation or args.rapier_friction is not None:
                parser.error("--limestone uses the published dimensions and release angles only")
            result = limestone()
        else:
            limits = _limits(args.variation) if args.variation else None
            result = predict(args.design or BLOCK, 2 if args.angle_deg is None else args.angle_deg, limits,
                             static_friction=args.rapier_friction)
            if args.rapier_friction is not None:
                if args.design:
                    parser.error("--rapier-friction supports the default weighted-block geometry")
                result["shared_simulation"] = shared_comparison(result, args.rapier_friction)
        print(json.dumps(result, indent=2, allow_nan=False))
    except (ValueError, TypeError, OSError, SchemaError, ArithmeticError, RecursionError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
