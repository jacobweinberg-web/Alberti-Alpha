"""Paired analytical patch tests for the explicit linear tetrahedral solver."""

import json
from math import isclose
from pathlib import Path
from random import Random

from tcad.solid import analyze

FAMILIES = ("axial_stress", "axial_displacement", "restraint")
STUDY = Path(__file__).resolve().parents[3] / "examples/solid_block/study.json"


def evaluate(family: str, index: int, seed: int, defect: bool) -> tuple[str, str, dict]:
    if family not in FAMILIES:
        raise ValueError(f"Unknown structural family {family}")

    rng = Random(f"{seed}:{family}:{index}")
    length, width, height = rng.randint(20, 80), rng.randint(6, 18), rng.randint(6, 18)
    modulus = rng.choice((70000, 110000, 200000))
    strength = rng.uniform(40, 160)
    margin = rng.uniform(0.03, 0.3)
    sign = -1 if index % 2 else 1
    area = width * height
    force = sign * strength * (1 - margin) * area
    reference = force * length / (area * modulus)
    if defect and family == "axial_stress":
        force = sign * strength * (1 + margin) * area
    if defect and family == "axial_displacement":
        modulus *= 1 - margin

    data = json.loads(STUDY.read_bytes())
    data["nodes_mm"] = [[x * length / 40, y * width / 10, z * height / 10] for x, y, z in data["nodes_mm"]]
    data["material"].update(young_modulus_mpa=modulus, yield_strength_mpa=strength,
                            poisson_ratio=rng.uniform(0.18, 0.4))
    # The end face diagonal is shared by two equal triangles. Its nodes each
    # carry twice the force of either opposite corner for uniform traction.
    data["loads"] = [{"nodes": [16, 19], "total_force_n": [2 * force / 3, 0, 0]},
                     {"nodes": [17, 18], "total_force_n": [force / 3, 0, 0]}]
    extension = force * length / (area * modulus)
    expected = reference if family == "axial_displacement" else extension
    data["displacement_references"][0].update(expected_mm=expected, tolerance_mm=abs(expected) * 0.01)
    data["provenance"].update(geometry="Synthetic rectangular bar with 24 tetrahedra.",
                              loads="Synthetic signed axial traction with optional blocked transverse load.")
    params = {"dimensions_mm": [length, width, height], "material": data["material"], "force_n": force,
              "analytical_stress_mpa": abs(force) / area, "analytical_extension_mm": extension,
              "reference_mm": expected}

    if family == "restraint" and defect:
        axis = "xyz"[index % 3]
        fixed = next(group["nodes"] for group in data["supports"] if group["axes"] == axis)
        load = {"nodes": [rng.choice(fixed)], "total_force_n": [0, 0, 0]}
        load["total_force_n"]["xyz".index(axis)] = force * 10
        params["blocked_load"] = load
        data["loads"].append(load)

    try:
        result = analyze(data)
    except ValueError as exc:
        if "blocked_load" in params and str(exc).startswith(f"All {axis} loads act on restrained {axis} "):
            return "fail", str(exc), params
        raise

    stress = result["max_von_mises_mpa"]
    comparison, = result["displacement_comparisons"]
    measured = comparison["predicted_mm"]
    detail = f"Peak stress {stress:g} MPa, signed extension {measured:g} mm"
    if "blocked_load" in params:
        return "pass", detail + ", accepted a fully restrained load", params
    if not (result["elastic_crosscheck"]["within_tolerance"]
            and isclose(measured, extension, rel_tol=1e-8)
            and all(isclose(value, abs(force) / area, rel_tol=1e-8) for value in result["von_mises_mpa"])):
        return "error", detail + ", solution disagrees with equilibrium or the analytical field", params
    if family == "axial_displacement":
        return ("pass" if comparison["within_tolerance"] else "fail"), detail + f", target {expected:g} mm +/-1%", params
    if family == "axial_stress":
        return ("fail" if result["yield_screen"] == "at_or_above_yield" else "pass"), detail + f", yield {strength:g} MPa", params
    return "pass", detail, params
