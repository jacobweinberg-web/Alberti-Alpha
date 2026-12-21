"""Read the declared design and identify historical artifacts without rebuilding it."""

import json
from pathlib import Path

from tcad import objectives
from tcad.calibration_evidence import evidence_for
from tcad.pipeline import BUILD_DIR, _stale_reason, objectives_changed, verification_status
from tcad.schema import Design, SchemaError, Subsystem, load_design


_REBUILD = "For a trusted design, run tcad build <design> --json --require-pass outside MCP, then call tcad_inspect again."


def design_schema(kind: str) -> dict:
    if kind not in ("design", "subsystem"):
        raise ValueError("Expected design or subsystem")
    return (Design if kind == "design" else Subsystem).model_json_schema(by_alias=True)


def _diagnosis(tree, report, verdict):
    from tcad.retention_repair import diagnose_retention
    from tcad.visual_review import packet_for, summary

    fields = ("id", "kind", "subject", "metric", "status", "detail", "value", "limit", "min", "max")
    issues = [{"section": section, **{key: row[key] for key in fields if key in row}}
              for section in ("checks", "budgets", "requirements")
              for row in report.get(section, []) if row["status"] != "pass"]
    failures = [row for row in issues if row["status"] == "fail"]
    unchecked = [row for row in issues if row["status"] != "fail"]
    retention = diagnose_retention(tree, report)
    actions = [pull["guidance"] for pull in retention if pull["status"] != "pass"]
    if failures:
        actions.append("Compare the failed measurements with the declared limits. Fix the design without relaxing its targets.")
    if unchecked or report.get("open"):
        actions.append("Resolve the missing evidence in unchecked and open. Report any remaining gaps.")
    if verdict != "passed":
        actions.append(_REBUILD)
    else:
        actions.append("Compare the declared scope with the original brief. Review not_checked before relying on this build.")
    try:
        visual = summary(*packet_for(tree, report))
    except (ValueError, TypeError, OSError, KeyError):
        visual = {"status": "unavailable"}
    return {
        "verdict": verdict, "failures": failures, "unchecked": unchecked, "next_actions": actions,
        "retention": retention, "visual_review": visual, "open": report.get("open", []),
        "not_checked": report.get("not_checked", []),
    }


def _last_build(directory: Path, tree) -> dict:
    files = ("report.json", "model.glb", "entities.json", "brief.json")
    artifacts = {name: (directory / name).is_file() for name in files}
    history = {"historical_only": True, "artifacts": artifacts, "inputs_match": False,
               "verdict": None, "next_actions": [_REBUILD]}
    if not artifacts["report.json"]:
        return {**history, "report_status": "missing"}
    try:
        if directory.resolve() != directory or (directory / "report.json").is_symlink():
            return {**history, "report_status": "invalid"}
        with (directory / "report.json").open("rb") as stream:
            raw = stream.read(8 * 1024**2 + 1)
        if len(raw) > 8 * 1024**2:
            return {**history, "report_status": "oversized"}
        report = json.loads(raw)
        if not isinstance(report, dict) or not isinstance(report.get("design"), str):
            return {**history, "report_status": "invalid"}
        if report["design"] != tree.spec.id:
            return {**history, "report_status": "different_design"}
        verdict = verification_status(report)
        history["objectives_match"] = not objectives_changed(tree, report)
        if reason := _stale_reason(tree, report):
            return {**history, "report_status": "stale", "stale_reason": reason,
                    "reported_verdict": None if verdict == "passed" else verdict}
        result = _diagnosis(tree, report, verdict)
        result["coverage"] = report.get("coverage")
        keys = ("id", "metric", "structural_case", "status", "value", "detail", "numerical_check", "evidence",
                "height_sensitivity", "input_sensitivity", "input_bounds", "criteria")
        result["shaft_fits"] = [row for row in report.get("checks", []) if row.get("kind") == "shaft_fit"]
        result["shaft_assembly"] = [row for row in report.get("checks", [])
                                    if row.get("kind", "").startswith("shaft_") and row["kind"] != "shaft_fit"]
        result["requirements"] = [{key: row[key] for key in keys if key in row}
                                  for row in report.get("requirements", [])]
        result["structural_cases"] = {
            name: {key: case[key] for key in ("piece", "relative_change", "error", "stress_view") if key in case}
            for name, case in report.get("structural_cases", {}).items()
        }
        for key in ("source_sha256", "model_sha256", "requirements_sha256", "physics_sha256"):
            result[key] = report.get(key)
    except (OSError, ValueError, KeyError, TypeError, AttributeError, RecursionError):
        return {**history, "report_status": "unreadable"}
    return {**history, **result, "report_status": "available", "inputs_match": True, "reported_verdict": verdict}


def inspect_design(path: Path) -> dict:
    from tcad.shaft_catalog import recommendations
    try:
        tree = load_design(path)
        memory = objectives.inspect(tree)
    except SchemaError as exc:
        raise ValueError(str(exc)) from exc
    return {
        "schema": "tcad.design-inspection/1",
        "engineering_verification": False,
        "objectives": memory,
        "calibration": evidence_for(tree),
        "design": tree.spec.model_dump(mode="json", by_alias=True, exclude_none=True),
        "subsystems": [
            {
                "directory": node.directory.relative_to(tree.root).as_posix(),
                **node.spec.model_dump(mode="json", by_alias=True, exclude_unset=True),
                **recommendations(node.spec),
            }
            for node in tree.walk()
        ],
        "last_build": _last_build(tree.root / BUILD_DIR, tree),
    }
