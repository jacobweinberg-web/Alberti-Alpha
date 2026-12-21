"""Compare elastic and history-dependent responses to measured S1-L1 loading."""

import csv
import hashlib
import io
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import nnls

from tcad.beam_study import elastic_mesh, tube_bending
from tcad.structures import Cantilever


def score(points, compliance):
    errors = [force * compliance - measured for force, measured in points]
    return metrics(errors, [d for _, d in points])


def metrics(errors, observations):
    rms = math.sqrt(math.fsum(e**2 for e in errors) / len(errors))
    measured_rms = math.sqrt(math.fsum(d**2 for d in observations) / len(errors))
    return dict(count=len(errors), rms_mm=rms, max_abs_mm=max(map(abs, errors)),
                relative_to_measured_rms_pct=100 * rms / measured_rms)


def history_columns(forces, radius):
    columns = [np.ones(len(forces)), forces]
    if radius:
        # A play operator tracks the past force until it leaves the current band.
        state = 0.0
        memory = []
        for force in forces:
            state = min(force + radius, max(force - radius, state))
            memory.append(state)
        columns.append(memory)
    return np.column_stack(columns)


def cyclic_response(points, section_compliance):
    # Rising zero crossings at workbook rows 494 and 990 close the two fit cycles.
    # Later boundaries only partition the error report.
    ends = (990, 1484, 1979, 2474, 2969)
    forces, observed = np.asarray(points[:ends[-1] - 3]).T
    split = ends[0] - 3

    def fit(radius):
        x = history_columns(forces[:split], radius)
        # Leave the displacement offset free but disallow negative incremental compliance.
        loads = x[:, 1:]
        target = observed[:split]
        slopes, _ = nnls(loads - loads.mean(axis=0), target - target.mean())
        coefficients = np.r_[target.mean() - loads.mean(axis=0) @ slopes, slopes]
        return np.linalg.norm(x @ coefficients - observed[:split]), radius, coefficients

    def evaluate(fitted):
        _, radius, coefficients = fitted
        errors = history_columns(forces, radius) @ coefficients - observed
        return dict(offset_mm=coefficients[0], elastic_mm_per_n=coefficients[1],
                    play_radius_n=radius, play_mm_per_n=coefficients[2] if radius else 0.0,
                    fit=metrics(errors[:split], observed[:split]),
                    later=metrics(errors[split:], observed[split:]),
                    later_cycles=[dict(rows=[a+1, b], **metrics(errors[a-3:b-3], observed[a-3:b-3]))
                                  for a, b in zip(ends, ends[1:])])

    # Use the same zero offset and free linear compliance terms in both models.
    linear = evaluate(fit(0))
    peak = max(abs(forces[:split]))
    play = evaluate(min(fit(peak * i / 20) for i in range(1, 20)))
    return dict(fit_rows=[4, 990], evaluation_rows=[991, 2969], independent_specimen=False,
                affine=linear, history=play,
                apparent_extra_compliance_mm_per_n=linear["elastic_mm_per_n"] - section_compliance)


def diagnose(ramp, cycles, bending, beam):
    # Simple web-area shear estimate. Do not infer the clamp stiffness from
    # this residual: sensor motion and member compliance are confounded.
    shear = 1650 / ((200000 / (2 * (1 + 0.30))) * (2 * 6 * 108))
    fitted = math.fsum(f*d for f, d in ramp) / math.fsum(f*f for f, _ in ramp)
    section = tube_bending(width_mm=80, height_mm=120, wall_mm=6, outer_radius_mm=20.1,
                           flat_modulus_mpa=185778, corner_modulus_mpa=185360)
    rounded = beam.model_copy(update={"width_mm": 12 * section["inertia_mm4"] / 120**3})
    measured = rounded.model_copy(update={"young_modulus_mpa": section["effective_modulus_mpa"]})
    corrected = elastic_mesh(measured, 16)["linear_tip_deflection_mm"]
    models = {"bending": bending, "bending_with_web_shear": bending + shear,
              "rounded_only": elastic_mesh(rounded, 16)["linear_tip_deflection_mm"],
              "published_section": corrected,
              "empirical_system": fitted}
    return {
        "independent_specimen": False,
        "fit_rows": [4, 120], "evaluation_rows": [121, 3000],
        "published_section": section,
        "published_endpoint_mm": corrected * ramp[-1][0],
        "cyclic_response": cyclic_response(ramp + cycles, corrected),
        "residual_compliance_mm_per_n": fitted - corrected,
        "models": {name: dict(compliance_mm_per_n=slope, ramp=score(ramp, slope),
                              later=score(cycles, slope))
                   for name, slope in models.items()},
    }


def compare() -> dict:
    raw = Path(__file__).with_name("S1_L1.csv").read_bytes().replace(b"\r\n", b"\n")
    digest = hashlib.sha256(raw).hexdigest()
    if digest != "31bf2cea80ea47a06a9a4cc2ae0331bc32d71f1599f11c3c483f135a4dac35be":
        raise ValueError("Unexpected S1-L1 measurements")
    # Preserve major-axis I only. Equivalent solid mass and plastic response are invalid.
    inertia = (80 * 120**3 - 68 * 108**3) / 12
    beam = Cantilever.model_validate({
        "schema": "tcad.cantilever/1", "length_mm": 1650, "height_mm": 120,
        "width_mm": 12 * inertia / 120**3, "young_modulus_mpa": 200000,
        "tip_force_n": 1, "density_kg_m3": 8000, "yield_strength_mpa": 200,
        "tangent_modulus_mpa": 0,
    })
    compliance = elastic_mesh(beam, 16)["linear_tip_deflection_mm"]
    rows = []
    for row in csv.DictReader(io.StringIO(raw.decode("ascii"))):
        force = 1000 * float(row["force_kn"])
        measured = float(row["displacement_mm"])
        predicted = force * compliance
        rows.append(dict(row=int(row["row"]), force_n=force, measured_mm=measured,
                         predicted_mm=predicted, error_mm=predicted - measured))
    errors = [r["error_mm"] for r in rows]
    rms = math.sqrt(sum(x*x for x in errors) / len(errors))
    span = max(r["measured_mm"] for r in rows) - min(r["measured_mm"] for r in rows)
    later = Path(__file__).with_name("S1_L1_cycles.csv").read_bytes().replace(b"\r\n", b"\n")
    cycles_digest = hashlib.sha256(later).hexdigest()
    if cycles_digest != "6661635e2e22575608d84eb97ba08d5c5c7ae7d50dcbd4fb98a3848491098065":
        raise ValueError("Unexpected S1-L1 cyclic measurements")
    cycles = [(1000 * float(r["force_kn"]), float(r["displacement_mm"]))
              for r in csv.DictReader(io.StringIO(later.decode("ascii")))]
    return {
        "source": "https://doi.org/10.5281/zenodo.10829958", "csv_sha256": digest,
        "engineering_verification": False, "held_out": False,
        "young_modulus_mpa": beam.young_modulus_mpa, "inertia_mm4": inertia,
        "compliance_mm_per_n": compliance, "rms_mm": rms, "span_normalized_rms_pct": 100*rms/span,
        "max_abs_mm": max(map(abs, errors)), "samples": rows,
        "cycles_csv_sha256": cycles_digest,
        "diagnosis": diagnose([(r["force_n"], r["measured_mm"]) for r in rows], cycles, compliance, beam),
    }


if __name__ == "__main__":
    print(json.dumps(compare(), allow_nan=False, indent=2))
