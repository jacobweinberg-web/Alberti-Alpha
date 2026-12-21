"""Build-time structural screens on current, piece-local CAD geometry."""
import hashlib
import math
from pathlib import Path
from tempfile import TemporaryDirectory

from build123d import export_step

from tcad.solid import LINEARIZATION_LIMIT
from tcad.structural_study import solve
from tcad.stress_view import render

RELATIVE_LIMIT = 0.05
STRESS = "max_von_mises_mpa"
DISPLACEMENT = "max_displacement_mm"


def _trial(study: dict, path: Path):
    result = solve(study, step=path)
    geometry = result["geometry"]
    peak = max(math.hypot(*u) for u in result["displacements_mm"])
    if not math.isfinite(peak):
        raise ValueError("Non-finite displacement")
    return {
        "geometry": geometry,
        "equilibrium": result["elastic_crosscheck"],
        STRESS: result[STRESS],
        DISPLACEMENT: peak,
        "peak_element": result["peak_element"],
    }, result


def simulate(case, part, out: Path) -> dict:
    """Run once per load case, regardless of the number of requirements."""
    study = case.study.model_dump(mode="json", by_alias=True)
    evidence = {"piece": case.piece, "study": study, "engineering_verification": False,
                "frame": "piece_local", "relative_limit": RELATIVE_LIMIT, "trials": []}
    if case.uncertainty is not None:
        evidence["uncertainty"] = case.uncertainty.model_dump()
    if part is None:
        return {**evidence, "error": "No rebuilt solid for this piece"}
    try:
        with TemporaryDirectory(prefix="tcad-study-") as directory:
            path = Path(directory) / "piece.step"
            if not export_step(part, path):
                raise ValueError("Could not export the current piece to STEP")
            for size in (study["size_mm"], study["size_mm"] / 2):
                trial, result = _trial({**study, "size_mm": size}, path)
                evidence["trials"].append(trial)
                if not trial["equilibrium"]["within_tolerance"]:
                    raise ValueError("Force or moment equilibrium failed")
        coarse, fine = evidence["trials"]
        if coarse["geometry"]["step_sha256"] != fine["geometry"]["step_sha256"]:
            raise ValueError("Different geometry across mesh sizes")
        if fine["geometry"]["elements"] <= coarse["geometry"]["elements"]:
            raise ValueError("Refinement did not increase the element count")
        evidence["relative_change"] = {}
        for metric in (STRESS, DISPLACEMENT):
            a, b = coarse[metric], fine[metric]
            evidence["relative_change"][metric] = abs(a - b) / max(abs(a), abs(b)) if a or b else 0.0
        page = render(result["mesh_study"], result).encode()
        name = "stress-" + hashlib.sha256(page).hexdigest() + ".html"
        target = out / name
        if not target.exists():
            with target.open("xb") as stream:
                stream.write(page)
        elif hashlib.sha256(target.read_bytes()).hexdigest() != hashlib.sha256(page).hexdigest():
            raise ValueError("Existing stress view does not match its hash")
        evidence["stress_view"] = name
    except (ArithmeticError, ValueError, OSError, RuntimeError) as error:
        evidence["error"] = str(error)[:500]
    return evidence


def linearization_issue(evidence: dict, factor: float = 1.0) -> str | None:
    """With proportional loads the omitted term scales quadratically, linear strain linearly."""
    for trial in evidence["trials"]:
        deformation = trial.get("equilibrium", {}).get("deformation")
        if not deformation or "max_omitted_strain" not in deformation:
            return "Missing deformation evidence. Rebuild with the current structural solver."
        peak = deformation["max_abs_principal_strain"]
        omitted = deformation["max_omitted_strain"] * factor
        if not math.isfinite(omitted) or omitted > LINEARIZATION_LIMIT * peak:
            return (f"Deformation exceeds the linearization limit. At displacement factor {factor:.6g}, "
                    f"omitted strain {omitted * factor:.6g} exceeds {LINEARIZATION_LIMIT:.0%} of "
                    f"peak linear strain {peak * factor:.6g}. Use a geometrically nonlinear study.")
    return None


def evaluate(evidence: dict, metric: str, limit: float, *, yield_limit=False) -> dict:
    """A repeatable limit violation remains a failure even if its magnitude is uncertain."""
    if "error" in evidence:
        return {"status": "not_checked", "value": None, "detail": evidence["error"]}
    if issue := linearization_issue(evidence):
        return {"status": "not_checked", "value": None, "detail": issue}
    change = evidence["relative_change"][metric]
    values = [trial[metric] for trial in evidence["trials"]]
    exceeds = [v >= limit if yield_limit else v > limit for v in values]
    detail = f"{metric} {values[0]:.6g} and {values[1]:.6g}, limit {limit:g}, mesh change {change:.2%}"
    if all(exceeds):
        return {"status": "fail", "value": max(values), "detail": detail}
    if any(exceeds) or change > RELATIVE_LIMIT:
        return {"status": "not_checked", "value": None, "detail": "Mesh-sensitive result. " + detail}
    if not yield_limit:
        strength = evidence["study"]["material"]["yield_strength_mpa"]
        if any(t[STRESS] >= strength for t in evidence["trials"]):
            return {"status": "not_checked", "value": None, "detail": "Linear model reached yield. " + detail}
    nominal = {"status": "pass", "value": max(values), "detail": detail}
    bounds = evidence.get("uncertainty")
    if not bounds:
        return nominal
    # Fixed supports, uniform isotropic E and proportional forces give K = E K0.
    # Stress scales with load alone. Displacement scales with load / E.
    force = bounds["load_fraction"]
    if issue := linearization_issue(evidence, (1 + force) / (1 - bounds["young_modulus_fraction"])):
        return {"status": "not_checked", "value": None, "detail": issue}
    modulus = bounds["young_modulus_fraction"] if metric == DISPLACEMENT else 0
    lower = min(values) * (1 - force) / (1 + modulus)
    upper = max(values) * (1 + force) / (1 - modulus)
    stress = max(t[STRESS] for t in evidence["trials"]) * (1 + force)
    strength = evidence["study"]["material"]["yield_strength_mpa"] * (1 - bounds["yield_strength_fraction"])
    if not all(map(math.isfinite, (lower, upper, stress, strength))):
        return {"status": "not_checked", "value": None, "detail": "Non-finite uncertainty bound"}
    nominal["input_bounds"] = {"lower": lower, "upper": upper, "peak_stress_upper_mpa": stress,
                               "yield_lower_mpa": strength, "reference": bounds["reference"],
                               "basis": "declared_linear_elastic", "within_elastic_range": stress < strength}
    nominal["detail"] += f". Declared bounds [{lower:.6g}, {upper:.6g}]"
    if stress >= strength or upper > limit:
        reason = (f"stress could reach yield ({stress:.6g} vs {strength:.6g} MPa)"
                  if stress >= strength else "upper bound exceeds the requirement")
        nominal.update(status="not_checked", detail=f"{nominal['detail']}. Unresolved because {reason}.")
    return nominal
