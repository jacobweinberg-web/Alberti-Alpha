"""Schema dispatch for data-only structural studies."""
import hashlib
import json
from pathlib import Path

from tcad.beam_study import analyze_beam
from tcad.solid import Solid, analyze
from tcad.step_study import StepStudy, prepare
from tcad.structures import Cantilever


def schema(kind: str) -> dict:
    return {"cantilever": Cantilever, "solid": Solid, "step-solid": StepStudy}[kind].model_json_schema()


def _unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"Duplicate field {key}")
        result[key] = value
    return result


def run(path: Path, step: Path | None = None, html: Path | None = None) -> dict:
    with path.open("rb") as stream:
        raw = stream.read(8 * 1024**2 + 1)
    if len(raw) > 8 * 1024**2:
        raise ValueError("Study exceeds 8 MiB")
    try:
        data = json.loads(raw.decode("utf-8-sig"), object_pairs_hook=_unique)
    except RecursionError as exc:
        raise ValueError("Study JSON is nested too deeply") from exc
    if not isinstance(data, dict):
        raise ValueError("Expected a JSON study object")
    result = solve(data, step, html)
    return {**result, "input_sha256": hashlib.sha256(raw).hexdigest()}


def solve(data: dict, step: Path | None = None, html: Path | None = None) -> dict:
    if data.get("schema") == "tcad.solid/1":
        if step is not None:
            raise ValueError("Solid studies require a supplied mesh and cannot use --step")
        result = analyze(data)
    elif data.get("schema") == "tcad.step-solid/1":
        if step is None:
            raise ValueError("Automatic meshing requires --step")
        data, geometry = prepare(data, step)
        result = {**analyze(data), "geometry": geometry, "mesh_study": data}
    elif data.get("schema") == "tcad.cantilever/1":
        if html:
            raise ValueError("The stress view requires a solid study")
        result = analyze_beam(data, step)
    else:
        raise ValueError("Expected tcad.cantilever/1, tcad.solid/1 or tcad.step-solid/1")
    converged = result["elastic_crosscheck"]["within_tolerance"]
    if "section_response" in result:
        factor = result["section_response"]["yield_safety_factor"]
        below_yield = factor is None or factor > 1
    else:
        below_yield = result["yield_screen"] == "below_yield"
    matches = all(row["within_tolerance"] for row in result.get("displacement_comparisons", []))
    result["solver_status"] = "passed" if converged else "failed"
    result["screening_verdict"] = "passed" if converged and below_yield and matches else "failed"
    deformation = result["elastic_crosscheck"].get("deformation")
    if deformation and not deformation["within_linearization_limit"]:
        result["screening_verdict"] = "not_checked"
        result["screening_reason"] = "Deformation exceeds the linearization limit. Use a geometrically nonlinear study."
    if html:
        from tcad.stress_view import render

        if html.suffix.lower() != ".html":
            raise ValueError("Provide a new .html file for the stress view")
        page = render(data, result)
        with html.open("x", encoding="utf8") as stream:
            stream.write(page)
    return result
