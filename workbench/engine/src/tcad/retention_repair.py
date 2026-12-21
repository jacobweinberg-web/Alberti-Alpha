"""Read the CAD pull checks independently of simulated travel and holding torque."""


def _by_id(rows):
    # Two rows with the same ID cannot establish which result applies.
    unique = {}
    for row in rows:
        key = row["id"]
        unique[key] = row if key not in unique else None
    return unique


def _evidence(checks, kind, joint, target):
    row = checks.get(f"{kind}:{joint}")
    if (not row or row.get("kind") != kind or row.get("subject") != joint
            or row.get("status") not in ("pass", "fail", "not_checked") or not row.get("detail")):
        return "missing", f"No unique {kind} result for {joint}."
    if row["status"] == "not_checked" or target is None:
        return "not_checked", row["detail"]
    sweep = checks.get(f"motion:{joint}")
    if not sweep or sweep.get("kind") != "motion":
        return "missing", f"Missing independent motion evidence for {joint}."
    if sweep.get("status") != "pass":
        return "not_checked", f"Resolve motion:{joint} before checking retention."
    return row["status"], row["detail"]


def _guidance(connection, target, status):
    if target is None:
        return ("An unbounded withdrawal screen cannot establish allowed play. If the hinge must "
                "stay captive, specify hinge.max_axial_play_mm for each direction and rebuild.")
    if status == "missing":
        return "Check the joint placement and rebuild to obtain both the motion and retention checks."
    if status == "not_checked":
        return ("Resolve the reported geometry or motion limitation and rebuild. If the pull cannot "
                "be evaluated, inspect physical capture manually. Playback constrains the joint.")
    if status == "pass":
        return "Check capture between sampled poses, assembly order, tolerances and stop strength separately."
    if connection.hinge:
        fix = (f"Model an installable keeper and opposing shoulder for {connection.moving}. "
               f"Block both axial pulls within {target['max_axial_play_mm']:g} mm each from the seated "
               "pose through the full angle range.")
    else:
        fix = (f"Extend the guide lips on {connection.still} over both outer edges of {connection.moving} "
               f"through the full stroke. Catch the declared pull within {target['max_play_mm']:g} mm.")
    return (f"{fix} Keep the play limit, travel and running clearance unchanged. "
            "Rebuild a separate copy and recheck motion and retention.")


def diagnose_retention(tree, report):
    """One result per requested pull check, plus any unbounded hinge screens."""
    checks = _by_id(report.get("checks", []))
    results = []
    for connection in tree.spec.connections:
        if connection.hinge:
            kind = "hinge_retention"
            limit = connection.hinge.max_axial_play_mm
            target = {"max_axial_play_mm": limit} if limit is not None else None
            if target is None and f"{kind}:{connection.id}" not in checks:
                continue
        elif connection.slide and connection.slide.retention:
            kind = "slide_retention"
            target = connection.slide.retention.model_dump(mode="json")
        else:
            continue
        status, detail = _evidence(checks, kind, connection.id, target)
        results.append(dict(check_id=f"{kind}:{connection.id}", joint=connection.id,
                            moving=connection.moving, fixed=connection.still, target=target,
                            status=status, detail=detail, guidance=_guidance(connection, target, status)))
    return results


def verify_retention(before, after, check_id):
    """Compare one named failure in fresh (tree, report) pairs. The caller checks the rest of the job."""
    tree, baseline = before
    revision, report = after
    original = next((row for row in diagnose_retention(*before) if row["check_id"] == check_id), None)
    if not original or original["status"] != "fail":
        raise ValueError(f"Original has no confirmed retention failure for {check_id}")
    joint = original["joint"]
    connection = next(c for c in tree.spec.connections if c.id == joint)
    if connection not in revision.spec.connections:
        raise ValueError(f"Retention target or connection changed for {check_id}")
    for field in ("requirements_sha256", "objective_stamp", "physics_sha256"):
        if not baseline.get(field) or baseline[field] != report.get(field):
            raise ValueError(f"The revisions differ in {field}")
    candidate = next(row for row in diagnose_retention(*after) if row["check_id"] == check_id)
    reasons = []
    if candidate["status"] != "pass":
        reasons.append(f"{check_id} is {candidate['status']}. {candidate['detail']}")
    else:
        # A hinge referenced by face can move even when its declaration is unchanged.
        a, b = (_by_id(build.get("joints", [])).get(joint) for build in (baseline, report))
        fields = ("kind", "piece", "moves", "origin_mm", "axis", "range")
        if not a or not b or any(a.get(key) is None or a[key] != b.get(key) for key in fields):
            raise ValueError(f"Missing or changed joint geometry for {check_id}")
    return dict(recovered=not reasons, reasons=reasons, original=original, candidate=candidate,
                engineering_verification=False)
