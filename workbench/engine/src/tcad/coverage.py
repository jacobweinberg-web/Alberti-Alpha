"""Link written dimensions to checks and flag unsupported approval limits."""

from __future__ import annotations

import re
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from tcad.pipeline import Report
    from tcad.schema import DesignTree


_NUMBER = r"(?:\d+(?:\.\d+)?|\.\d+)"
_MM = {"mm": 1, "cm": 10, "m": 1000, "inch": 25.4, "inches": 25.4}
_UPPER = re.compile(r"(?:\b(?:within|fits? (?:inside|in|within)|at most|up to|under|below|less than|"
                    r"no more than|max(?:imum)?(?: of)?|(?:must |shall |does )?not exceed|no larger than)"
                    r"\s*:?|<=?|≤)\s*$")
_AXIS = {"width": "x", "depth": "y", "height": "z"}
_SUFFIX = {"wide": "x", "deep": "y", "high": "z", "tall": "z", **_AXIS}
_LIMIT = re.compile(r"(?:[<>≤≥]=?|\b(?:at least|greater than|more than|minimum|min|must be))\s*:?\s*$")
_DIMENSION = re.compile(
    rf"(?<![\w.])(?P<values>{_NUMBER}(?:\s*(?:x|×|by|,\s*(?:and)?|and)\s*{_NUMBER})*)"
    r"\s*(?P<unit>mm|cm|m|inches|inch|kg|g|N|s|degrees?)\b",
    re.IGNORECASE,
)
_PROJECTION = re.compile(
    rf"(?<![\w.])(?:(?P<low>{_NUMBER})\s*(?:mm\s*)?(?:to|and|[-–—])\s*)?"
    rf"(?P<high>{_NUMBER})\s*mm\b", re.I,
)


def _protrusions(tree: DesignTree, mapped: list, unmapped: list, gaps: list) -> str:
    """Consume nut projection limits before general dimensions split ranges."""
    purpose = tree.spec.purpose or ""
    groups = [c for c in tree.spec.connections if c.fasten and c.fasten.nut]
    remaining = list(purpose)
    for match in _PROJECTION.finditer(purpose):
        before = purpose[max(0, match.start() - 80):match.start()].lower()
        after = purpose[match.end():match.end() + 48].lower()
        if not (re.match(r"\s*(?:(?:past|beyond|through) (?:the |each |a )?nuts?\b|(?:screw |bolt )?protrusion\b)", after)
                or re.search(r"\b(?:screws?|bolts?|tips?|threads?)\b[^.;,\d]*\b(?:protrud\w*|protrusion|stick[- ]?out)\b[^.;,\d]*$", before)):
            continue
        low = float(match["low"]) if match["low"] else None
        high = float(match["high"])
        strict = bool(re.search(r"(?:\b(?:under|below|less than|greater than|(?<!no )more than)|[<>])\s*$", before))
        prefix = re.search(r"\b(max|min)(?:imum)? (?:screw|bolt) (?:tip )?protrusion\s*(?:of|:|=)?\s*$", before)
        if low is None and not (_UPPER.search(before) or (prefix and prefix[1] == "max")):
            if prefix or re.search(r"(?:\b(?:at least|minimum|min|greater than|more than)|>=?|≥)\s*$", before):
                low, high = high, None
            else:
                low = high
        missing = []
        for group in groups:
            lower, upper = group.fasten.min_protrusion_mm, group.fasten.max_protrusion_mm
            if (low is not None and (lower is None or lower < low or (strict and lower == low))
                    or high is not None and (upper is None or upper > high or (strict and upper == high))):
                missing.append(group.id)
        if missing or not groups:
            unmapped.append(match[0])
            target = ", ".join(missing) or "a connection with nut: true"
            gaps.append(f"Check {match[0]} past the nut with min_protrusion_mm / max_protrusion_mm on {target}.")
        else:
            mapped.append({"mention": match[0], "field": "protrusion_mm",
                           "checks": [f"fasten:{c.id}" for c in groups]})
        remaining[match.start():match.end()] = " " * len(match[0])
    return "".join(remaining)


def _slot_context(before: str, after: str) -> bool:
    opening = r"\b(slots?|holes?|bores?|sockets?)\b"
    following = re.match(r"\s*(?:deep|wide|long|under\s+(?:(?:the|each)\s+)?)\s*" + opening, after)
    if following:
        return following[1].startswith("slot")
    preceding = re.findall(opening, re.split(r";|\.(?!\d)", before)[-1])
    return bool(preceding and preceding[-1].startswith("slot"))


def _opening_field(before: str, after: str) -> str | None:
    if _slot_context(before, after):
        if re.match(r"\s*(?:wide|width)\b", after):
            return "width_mm"
        if re.match(r"\s*(?:long|length)\b", after):
            return "length_mm"
    if re.match(r"\s*(?:(?:front|rear|back)\s+)?shanks?\b", after) or re.match(
        rf"\s*front and\s+{_NUMBER}\s*mm\s+(?:rear|back)\s+shanks?\b", after
    ) or (
        re.search(r"shanks? in front and\s*$", before) and re.match(r"\s+behind\b", after)
    ):
        return "shank_mm"
    if re.match(r"\s*(?:extra on (?:each|the) diameter|to each diameter|added to (?:the )?diameter|(?:diametral )?clearance)\b", after):
        return "clearance_mm"
    if re.match(r"\s*(?:(?:front|rear|back|blind|round)\s+)*(?:holes?|bores?|sockets?|diameter)\b", after):
        return "diameter_mm"
    if re.match(r"\s*(?:radial )?(?:sidewalls?|walls?)\b", after):
        return "min_wall_mm"
    if re.match(r"\s*(?:deep|depth)\b", after):
        return "depth_mm"
    if (re.match(r"\s*of material underneath\b", after)
            and re.search(r"\b(?:socket|bore|hole|slot)s?\b[^.;]*at least\s*$", before)):
        return "min_floor_mm"
    if re.match(r"\s*(?:floor|underneath|under\s+(?:(?:the|each)\s+)?(?:holes?|bores?|slots?|sockets?|\d+\s*mm deep holes?))\b", after):
        return "min_floor_mm"
    return None


def coverage(tree: DesignTree, report: Report) -> dict:
    """Trace declarations separately from whether a check ran or passed."""
    spec = tree.spec
    purpose = spec.purpose or ""
    statuses = {r["id"]: r["status"] for r in report.requirements}
    requirements = [
        {"id": req.id, "statement": req.statement, "status": statuses.get(req.id, "not_checked")}
        for req in spec.requirements
    ]
    limits = {(r["subject"], r["metric"]): r["status"] for r in report.budgets}
    budgets = []
    for owner in [spec, *(node.spec for node in tree.walk())]:
        for key, bound in owner.budgets.model_dump(exclude_none=True).items():
            rows = [(f"envelope_{axis}_mm", v) for axis, v in zip("xyz", bound)] if key == "envelope_mm" else [(key, bound)]
            for metric, value in rows:
                budgets.append({"subject": owner.id, "metric": metric, "limit": value,
                                "status": limits.get((owner.id, metric), "not_checked")})

    bores = [req for req in spec.requirements if req.bore is not None]
    slots = [req for req in spec.requirements if req.slot is not None]
    centers = {(r.bore.piece, r.bore.tag): r.bore.center_mm[:2] for r in bores}
    actual = {r["metric"]: r.get("value") for r in report.budgets if r["subject"] == spec.id}
    bounds = {r["metric"]: r["limit"] for r in budgets if r["subject"] == spec.id}
    sources = {metric: f"{spec.id}.{metric}" for metric in bounds}
    results = {r["id"]: r for r in report.requirements}
    for req in spec.requirements:
        if req.max is not None and req.max < bounds.get(req.metric, float("inf")):
            bounds[req.metric] = req.max
            sources[req.metric] = req.id
            actual[req.metric] = results.get(req.id, {}).get("value")
    # A bound over travel also bounds the built pose (position zero).
    for axis in "xyz":
        key = f"envelope_{axis}_mm"
        for scope in ("operating", "swept"):
            metric = f"{scope}_{key}"
            if metric in bounds and bounds[metric] < bounds.get(key, float("inf")):
                bounds[key], sources[key], actual[key] = bounds[metric], sources[metric], actual[metric]
    unresolved_limits = []
    descriptions = [purpose, *(node.spec.purpose or "" for node in tree.walk())]
    if not any(r.pin_lock for r in spec.requirements) and any(
        re.search(r"\b(?:(?:removable|locking|lock|clasp|latch) (?:locking )?pin|pin (?:clasp|lock|latch)|"
                  r"lock(?:s|ing)? (?:the )?(?:closed )?(?:lid|cover)\b.*\bpin)\b", text, re.I)
        for text in [spec.name, *descriptions, *(r.statement for r in spec.requirements)]
    ):
        unresolved_limits.append("Declare pin_lock_error_mm3 to check pin insertion, locking and released travel.")
    if any(c.slide for c in spec.connections) and not any(r.gate for r in spec.requirements) and any(
        re.search(r"\b(?:dispenser gate|sliding gate|aligned apertures)\b", text, re.I)
        for text in [spec.name, *descriptions]
    ):
        unresolved_limits.append("Declare gate_error_mm3 to check the open passage and closed coverage.")
    if any(r.gate for r in spec.requirements):
        for axis in "xyz":
            key = f"envelope_{axis}_mm"
            if key in bounds and not any(f"{scope}_{key}" in bounds for scope in ("operating", "swept")):
                unresolved_limits.append(f"Gate {key} covers only the built pose. Declare operating_{key} or swept_{key}.")
    if not any(r.connector for r in spec.requirements) and any(
        re.search(r"\b(?:connector|plug|usb(?:-c)?)\s+(?:opening|window|access|cutout|port|passage)s?\b", text, re.I)
        for text in descriptions
    ):
        unresolved_limits.append("Declare the connector opening, plug clearance and surrounding wall before approval.")
    if any(re.search(r"\b(?:captive|retained) (?:sliding )?(?:lid|cover|drawer)\b", text, re.I)
           for text in descriptions):
        for connection in spec.connections:
            if connection.slide and not connection.slide.retention:
                unresolved_limits.append(f"Declare a retention pull direction and play limit for {connection.id}.")
    strict_mass_conflicts = []
    mapped, unmapped, unresolved_bores = [], [], []
    for match in _DIMENSION.finditer(_protrusions(tree, mapped, unmapped, unresolved_limits)):
        unit = match["unit"].lower()
        values = [float(v) for v in re.findall(_NUMBER, match["values"])]
        after = purpose[match.end():match.end() + 64].lower()
        before = purpose[max(0, match.start() - 80):match.start()].lower()
        field, checks = None, []
        upper = _UPPER.search(before)
        prefix = re.search(r"\bmax(?:imum)? (?:(?:overall|assembled|assembly|total) )*(width|depth|height)\s*(?:of|:|=)?\s*$", before)
        axis = _AXIS[prefix[1]] if prefix else None
        if upper:
            preceding = re.search(r"\b(width|depth|height)\s*(?::|is|must be|shall be|of)?\s*$",
                                  before[:upper.start()])
            following = re.match(r"\s*(?:in )?(wide|deep|high|tall|width|height|depth)\b", after)
            if preceding:
                axis = _AXIS[preceding[1]]
            elif following and not _slot_context(before, after):
                axis = _SUFFIX[following[1]]
        requested = {}
        exact = re.search(r"\b(?:block|design|envelope|overall) (?:of )?exactly\s*$", before)
        if unit in _MM and len(values) == 3 and (upper or exact) and re.search(r"x|×|by", match["values"], re.I):
            requested = {f"envelope_{a}_mm": v * _MM[unit] for a, v in zip("xyz", values)}
        elif unit in _MM and len(values) == 1 and axis:
            requested = {f"envelope_{axis}_mm": values[0] * _MM[unit]}
        elif unit in ("g", "kg") and len(values) == 1 and upper:
            requested = {"mass_g": values[0] * (1000 if unit == "kg" else 1)}
        if requested:
            strict = bool(re.search(r"(?:\b(?:under|below|less than)|<)\s*$", before))
            minima = []
            for metric, target in requested.items():
                if exact:
                    lower = next((r for r in spec.requirements if r.metric == metric and r.min == target), None)
                    if lower is None or bounds.get(metric) != target:
                        unresolved_limits.append(f"Require both minimum and maximum {metric} of {target:g} for the exact envelope.")
                        continue
                    minima.append(lower.id)
                measured = actual.get(metric)
                if strict and measured is not None and measured >= target and metric == "mass_g":
                    strict_mass_conflicts.append(match[0])
                elif (metric not in bounds or bounds[metric] > target
                      or (strict and ((measured is None and bounds[metric] == target)
                                      or (measured is not None and measured >= target)))):
                    unresolved_limits.append(f"Check {metric} against the written limit of {target:g} "
                                             f"(budget {bounds.get(metric)}, measured {measured}).")
                else:
                    checks.append(sources[metric])
            if len(checks) == len(requested):
                field = "envelope_mm" if len(requested) == 3 else next(iter(requested))
                checks.extend(minima)
            else:
                checks = []
        elif unit == "mm" and len(values) == 2 and re.search(r"x|\u00d7|by", match["values"], re.I) and re.match(
                r"\s*(?:blind )?slots?\b", after):
            field = "slot_size_mm"
            checks = [r.id for r in spec.requirements if r.slot and [r.slot.length_mm, r.slot.width_mm] == values]
        elif unit == "mm" and len(values) == 1 and re.match(r"\s*(?:centers|centres|pitch|spacing)\b", after):
            field = "pitch_mm"
            pitches = [r for r in spec.requirements if r.pitch and r.pitch.pitch_mm == values[0]]
            checks = [r.id for r in pitches]
            if re.match(r"\s*(?:centers|centres|pitch|spacing)\s+(?:in\s+)?both (?:ways|directions|axes)\b", after):
                axes = set()
                for r in pitches:
                    for a, b in r.pitch.pairs:
                        start = centers.get((r.pitch.piece, a))
                        end = centers.get((r.pitch.piece, b))
                        if start and end and start != end:
                            axes.update((r.pitch.piece, i) for i in range(2) if start[i] == end[i])
                if not any((piece, 1 - i) in axes for piece, i in axes):
                    checks = []
        elif unit == "mm" and (field := _opening_field(before, after)):
            targets = bores
            if field in ("depth_mm", "min_floor_mm", "width_mm", "length_mm") and _slot_context(before, after):
                targets = slots
            matches = [r for r in targets if getattr(r.bore or r.slot, field) in values]
            if (field == "min_floor_mm" and len(values) == 1
                    and re.search(r"\beach (?:socket|hole|bore|slot)\b[^.;]*at least\s*$", before)):
                if all((r.bore or r.slot).min_floor_mm >= values[0] for r in targets):
                    checks = [r.id for r in targets]
            elif set(values) == {getattr(r.bore or r.slot, field) for r in matches}:
                checks = [r.id for r in matches]
        if checks:
            mapped.append({"mention": match[0], "field": field, "checks": checks})
        else:
            unmapped.append(match[0])
            if not requested and not field and (upper or _LIMIT.search(before)):
                unresolved_limits.append(f"Map the written limit {match[0]} to an explicit check.")
            if field and re.search(r"\b(?:bores?|holes?|sockets?|slots?|shanks?)\b", purpose, re.I):
                unresolved_bores.append(match[0])

    return {
        "advisory": True, "purpose": purpose, "unresolved_bores": unresolved_bores,
        "strict_mass_conflicts": strict_mass_conflicts,
        "unresolved_limits": unresolved_limits,
        "scope": "Selected numeric units in the design purpose only. Links indicate matching declarations, "
                 "never proof of intent or verification. Review spacing, tolerances and omitted conditions manually.",
        "requirements": requirements, "budgets": budgets, "mapped": mapped, "unmapped": unmapped,
    }
