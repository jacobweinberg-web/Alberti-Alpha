"""Bounded search over a trusted design's declared, discrete engineering choices."""

import json
import math
import shutil
from itertools import product
from pathlib import Path
from tempfile import TemporaryDirectory

from pydantic import BaseModel, ConfigDict, Field

from tcad import history, objectives
from tcad.manufacturing import publish_checked
from tcad.pipeline import run, stale
from tcad.schema import SchemaError, load_design


class Search(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)
    parameters: dict[str, list[int | float]] = Field(min_length=1, max_length=8)
    max_builds: int = Field(ge=1, le=32)


def _object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"Duplicate key: {key}")
        result[key] = value
    return result


def _read(path):
    with path.open("rb") as stream:
        raw = stream.read(65537)
    if len(raw) > 65536:
        raise ValueError(f"{path.name} exceeds 64 KiB")
    value = json.loads(raw, object_pairs_hook=_object)
    json.dumps(value, allow_nan=False)
    return value


def _options(search, params):
    if not isinstance(params, dict):
        raise ValueError("params.json must be an object")
    axes = []
    for name, values in search.parameters.items():
        start = params.get(name)
        if (type(start) not in (int, float) or start not in values or len(set(values)) != len(values)
                or len(values) < 2 or any(abs(v) > 1e100 for v in values)):
            raise ValueError(f"{name} needs distinct numeric choices including its starting value")
        axes.append(sorted(values))
    if math.prod(map(len, axes)) > 4096:
        raise ValueError("Search exceeds 4096 combinations")
    return axes


def _feedback(report, tree):
    requirements = {r.id: r for r in tree.spec.requirements}
    gaps = []
    issues = []
    for row in report.requirements + report.budgets:
        if row["status"] == "pass":
            continue
        label = row["id"] if "id" in row else f'{row["subject"]}.{row["metric"]}'
        issues.append(f'{label}: {row["detail"]}')
        if row["value"] is None:
            continue
        if "id" in row:
            req = requirements[row["id"]]
            bounds = [(req.min, -1), (req.max, 1)]
        else:
            bounds = [(row["limit"], 1)]
        for limit, direction in bounds:
            if limit is not None:
                gaps.append(max(0, direction * (row["value"] - limit)) / max(1, abs(limit)))
    issues.extend(f"{c.id}: {c.detail}" for c in report.checks if c.status != "pass")
    issues.extend(report.open)
    return issues, (len(issues), sum(gaps))


def isolated_trials(root: Path, out: Path, evaluate) -> dict:
    root = root.resolve()
    if out.exists() or out.is_symlink() or out.resolve().is_relative_to(root):
        raise SchemaError("Choose a new output directory outside the design")
    tree = load_design(root)
    objectives_before = objectives.inspect(tree)
    if tree.spec.question or objectives_before["changes"]:
        raise SchemaError("Resolve the design question or pending objectives before searching")
    if not tree.spec.requirements and not tree.spec.budgets.model_dump(exclude_none=True):
        raise SchemaError("Declare a measurable requirement or design budget first")
    files = history.design_files(tree)
    source = history.source_digest(tree)
    out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=out.parent, prefix=".tcad-search-") as tmp:
        seed = Path(tmp) / "seed"
        for name in files + [".tcad/objectives.json", "search.json"]:
            if name.startswith("build/") and name != "build/state.json":
                continue
            if (root / name).is_file():
                (seed / name).parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(root / name, seed / name)
        snapshot = load_design(seed)
        if (history.source_digest(snapshot) != source or objectives.inspect(snapshot) != objectives_before):
            raise SchemaError("Design changed while copying search inputs")
        results = Path(tmp) / "results"
        results.mkdir()
        result = evaluate(seed, results)
        current = load_design(root)
        if (history.source_digest(current) != source or objectives.inspect(current) != objectives_before
                or ("search" in result and _read(root / "search.json") != result["search"])):
            raise SchemaError("Design or search changed during completion")
        (results / "comparison.json").write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf8")
        if out.exists() or out.is_symlink():
            raise SchemaError("Output already exists")
        results.rename(out)
    return result


def complete_design(root: Path, out: Path) -> dict:
    return isolated_trials(root, out, _search)


def preview_concept(root: Path, out: Path) -> dict:
    """Inspect the entire provisional assembly without publishing it as a design revision."""
    from tcad.inspection_views import render

    def preview(seed: Path, results: Path) -> dict:
        report, tree = run(seed)
        data = report.to_json()
        issues, _ = _feedback(report, tree)
        model = seed / "build/model.glb"
        views, form = [], {}
        if model.is_file():
            shutil.copyfile(model, results / "model.glb")
            views, form = render(results / "model.glb", results)
        return {
            "stage": "concept",
            "notice": "Provisional layout only. Build and review the chosen design before relying on it.",
            "source_sha256": history.source_digest(tree),
            "requirements_sha256": data["requirements_sha256"],
            "checks": data["verdict"],
            "issues": issues,
            "not_checked": report.not_checked,
            "views": views,
            "form": form,
        }

    return isolated_trials(root, out, preview)


def _search(seed, results):
    search = Search.model_validate(_read(seed / "search.json"))
    params = _read(seed / "params.json")
    axes = _options(search, params)
    names = list(search.parameters)
    start = tuple(axis.index(params[name]) for name, axis in zip(names, axes))
    budget = search.max_builds
    remaining = set(product(*(range(len(axis)) for axis in axes)))
    attempts = []
    reference = best = winner = None
    point = start

    def distance(a, b):
        return sum(abs(x - y) for x, y in zip(a, b))

    for i in range(budget):
        remaining.remove(point)
        name = f"trial-{i:02}"
        folder = shutil.copytree(seed, results / name)
        values = {key: axis[j] for key, axis, j in zip(names, axes, point)}
        if point != start:
            (folder / "params.json").write_text(json.dumps(params | values, indent=2, allow_nan=False), encoding="utf8")
        built = {}
        report, tree = run(folder, on_built=built.update)
        data = report.to_json()
        identity = {key: data[key] for key in ("requirements_sha256", "objective_stamp", "physics_sha256")}
        if reference is None:
            reference = identity
        if identity != reference or stale(load_design(folder), data):
            raise SchemaError("Inputs, objectives or evaluator changed during search")
        issues, score = _feedback(report, tree)
        attempts.append({"folder": name, "parameters": values, "verdict": data["verdict"],
                         "measurements": {r["id"]: r["value"] for r in report.requirements},
                         "mass_g": report.mass_g,
                         "source_sha256": report.source_sha256, "issues": issues,
                         "steps_from_original": distance(point, start)})
        if data["verdict"] == "passed":
            winner = (name, report, tree, built)
            remaining = {p for p in remaining if distance(p, start) < distance(point, start)}
        if not remaining:
            break
        # Follow the trial with the fewest unresolved checks, then the smallest normalized violation.
        best = min(best or (score, point), (score, point))
        point = min(remaining, key=lambda p: (distance(p, best[1]), distance(p, start), p))

    if winner:
        name, report, tree, solids = winner
        if stale(load_design(tree.root), report.to_json()):
            raise SchemaError("Selected design changed before export")
        publish_checked(results / "package", report, tree, solids)
    return {"selected": winner[0] if winner else None, "reference": reference,
            "search": _read(seed / "search.json"),
            "stop": "budget" if remaining else "closest_pass" if winner else "exhausted",
            "attempts": attempts}
