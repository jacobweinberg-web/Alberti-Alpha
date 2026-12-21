"""Unscored diagnosis and replay of a controlled slide on a shared drive."""

import json
import math

from tcad.history import design_files
from tcad.lift import _VIEWER, _document
from tcad.pipeline import BUILD_DIR, _file_digest, stale, verification_status
from tcad.provenance import physics_identity
from tcad.retention_repair import diagnose_retention, verify_retention
from tcad.schema import load_design


def _drive_issue(transmission):
    control = transmission["travel_control"]
    budget = transmission.get("breakaway")
    sample = transmission.get("cutoff_motion")
    if not budget or not sample or sample["tick"] != control.get("cutoff", {}).get("tick"):
        return None
    sign = sample["direction"]
    stall = budget["stall_n_mm"]
    free = budget["frictionless_n_mm" if sign == 1 else "reverse_frictionless_n_mm"]
    demand = budget["forward_n_mm" if sign == 1 else "reverse_n_mm"]
    opposing = budget["reverse_n_mm" if sign == 1 else "forward_n_mm"]
    if control["status"] == "lost_hold":
        # Displacement is measured from the original arrival, not the later
        # reading that tripped the hold monitor.
        start = sample["position_mm"]
        end = transmission["joint_positions"][control["joint"]]["position"]
        if start is not None and (start - end) * sign * budget["slide_sign"] > 0 and opposing < 0:
            return ("backdrive", f"The load rolled back {abs(start-end):.4g} mm after cutoff. "
                    "Check passive braking under gravity and confirm the drive can still start in both directions.")
        return None
    if control["status"] != "no_progress" or control["cutoff"].get("pieces"):
        return None
    if sample["input_rpm"] * sign > 0:
        return ("slow_progress", "The shaft was still moving at cutoff. Check startup time, speed and damping.")
    if not math.isclose(abs(control["cutoff"]["input_torque_n_mm"]), stall):
        return None
    if free > stall and not math.isclose(free, stall):
        return ("insufficient_torque", f"Even without joint drag the load needs {free:.4g} N mm at startup. "
                f"Stall is {stall:.4g} N mm. Compare a documented drive replacement separately.")
    if free < stall < demand and not (math.isclose(stall, free) or math.isclose(stall, demand)):
        return ("friction_limited", f"Joint drag raises startup demand from {free:.4g} to {demand:.4g} N mm "
                f"against {stall:.4g} N mm stall. Check the joint resistance and drive rating independently.")
    return None


def diagnose(transmission):
    control = transmission["travel_control"]
    status = control["status"]
    cutoff = control.get("cutoff", {})
    pair = cutoff.get("pieces")
    if status == "no_progress" and pair and len(pair) == 2:
        detail = (f"Contact at cutoff between {pair[0]} and {pair[1]}. Inspect the swept solids on "
                  "each branch. If the CAD sweep confirms a stationary obstruction, repair its solid "
                  "and collision shapes in a separate copy. Rebuild and run tcad check-repair <original> <copy>.")
    else:
        detail = {
            "no_progress": "No contact pair at cutoff. Check drive load, resistance and expected speed before changing geometry.",
            "feedback_lost": "Check the slide encoder and shaft readings. A lost signal does not establish a collision.",
            "lost_hold": "The load left the target after cutoff. Check passive retention and backdrive under load.",
            "drive_off": "The drive switched off before arrival. Inspect the motor and shaft.",
            "running": "Playback ended while moving. Arrival remains untested.",
            "arrived": "Reached the commanded endpoint in preview.",
        }.get(status, "Travel was not completed.")
    issue = _drive_issue(transmission)
    if issue:
        detail = issue[1]
        if issue[0] != "slow_progress":
            option = "--replacement-drive" if issue[0] == "insufficient_torque" else "--friction-joint <joint>"
            detail += f" Test one supported change in a copy with tcad check-repair <original> <copy> {option}."
    return dict(**control, detail=detail, diagnosis=issue[0] if issue else None,
                breakaway=transmission.get("breakaway"), cutoff_motion=transmission.get("cutoff_motion"),
                joint_positions=transmission["joint_positions"], input_torque_n_mm=transmission["input_torque_n_mm"])


def _read(root):
    tree = load_design(root)
    report = json.loads((root / BUILD_DIR / "report.json").read_bytes())
    if stale(tree, report) or not report.get("model_sha256"):
        raise ValueError(f"Rebuild {root} before comparing revisions")
    if not tree.spec.shaft_network or not tree.spec.shaft_network.travel_control:
        raise ValueError("Expected a slide with shaft_network.travel_control")
    return tree, report


def _files(tree):
    names = {name for name in design_files(tree) if not name.startswith(f"{BUILD_DIR}/")}
    if (tree.root / "visual-brief.txt").exists():
        names.add("visual-brief.txt")
    return {name: _file_digest(tree.root / name) for name in names}


def _load_signature(root, support):
    # A stationary part can also be imported by another part's generator.
    # Compare the exported load and poses, even with identical manifests.
    nodes = _document((root / BUILD_DIR / "model.glb").read_bytes())["nodes"]
    return {nodes[i]["name"]: (nodes[i]["matrix"], nodes[i]["extras"])
            for i in nodes[0]["children"] if nodes[i]["name"] != support}


def _same_moments(x, y):
    # Kernel integration can leave roundoff in nominally zero products of inertia.
    if isinstance(x, list) and isinstance(y, list):
        return len(x) == len(y) and all(_same_moments(a, b) for a, b in zip(x, y))
    return math.isclose(x, y, rel_tol=1e-12, abs_tol=1e-12)


def _same_load(a, b):
    if a.keys() != b.keys():
        return False
    for piece, (pose, body) in a.items():
        other_pose, other = b[piece]
        if pose != other_pose or body.keys() != other.keys():
            return False
        for key, value in body.items():
            if value != other[key] and (key not in ("mass_g", "center_of_mass_mm", "inertia_g_mm2")
                                        or not _same_moments(value, other[key])):
                return False
    return True


def _support(tree, report, fault):
    pair = fault.get("cutoff", {}).get("pieces", [])
    if fault["status"] != "no_progress" or len(set(pair)) != 2:
        raise ValueError("Original must reproduce a no-progress stop with a contact pair")
    moving = {piece: j["id"] for j in report["joints"] for piece in j["moves"]}
    loose = {c.moving for c in tree.spec.connections if c.contact}
    stationary = set(pair) - moving.keys() - loose - set(tree.spec.shaft_network.pieces())
    carried = set(pair) & moving.keys()
    if len(stationary) != 1 or len(carried) != 1:
        raise ValueError("Expected a moving part against one stationary support")
    body, support = carried.pop(), stationary.pop()
    sweep = "motion:" + moving[body]
    # Motion checks currently identify the two solids only in their witness text.
    if not any(row["id"] == sweep and row["status"] == "fail"
               and row["detail"].startswith(f"{body} hits {support} at ") for row in report["checks"]):
        raise ValueError("The CAD sweep did not confirm this contact pair")
    return support, sweep


def _same_job(before, after, support, *, replacement=False):
    tree, original = before
    revision, candidate = after
    for field in ("requirements_sha256", "objective_stamp", "physics_sha256"):
        if field == "requirements_sha256" and replacement:
            continue
        if not original.get(field) or original[field] != candidate.get(field):
            raise ValueError(f"The revisions differ in {field}")
    allowed = "design.yaml"
    if support is not None:
        part = tree.by_id()[support]
        if not part.spec.source:
            raise ValueError("Expected a modeled part")
        allowed = (part.directory / part.spec.source).relative_to(tree.root).as_posix()
    a, b = _files(tree), _files(revision)
    if a.keys() != b.keys() or {key for key in a if a[key] != b[key]} != {allowed}:
        raise ValueError(f"Only {allowed} may change for this comparison")
    if not _same_load(_load_signature(tree.root, support), _load_signature(revision.root, support)):
        raise ValueError("Other bodies, placements or load properties changed")


def _parameter_change(before, after, issue, friction_joint, replacement):
    # Compare validated designs after putting back exactly one allowed value.
    tree, _ = before
    saved = tree.spec
    revised = after[0].spec.model_copy(deep=True)
    if replacement:
        if issue != "insufficient_torque":
            raise ValueError("Original does not demonstrate insufficient stall torque")
        left, right = saved.shaft_network.drive, revised.shaft_network.drive
        field = "stall_n_mm"
    else:
        if issue not in ("friction_limited", "backdrive"):
            raise ValueError("Original does not demonstrate a joint resistance or backdrive problem")
        a, b = ({c.id: c for c in spec.connections}[friction_joint] for spec in (saved, revised))
        left, right = a.hinge or a.slide, b.hinge or b.slide
        field = "friction_n_mm" if a.hinge else "friction_n"
        if not left or type(left) is not type(right):
            raise ValueError("Expected the same slide or hinge")
    old, new = getattr(left, field), getattr(right, field)
    if old is None or new is None or old == new or (new > old) != (issue != "friction_limited"):
        raise ValueError(f"Expected a single explicit {field} change counteracting {issue}")
    setattr(right, field, old)
    if saved != revised:
        raise ValueError(f"Only {field} may change")
    _same_job(before, after, None, replacement=replacement)
    return dict(field=field, joint=friction_joint, original=old, candidate=new,
                assumption="Proposed rating or resistance. Physical implementation and measurement remain open.")


def _arrived(frame, target, tolerance, deadline):
    travel = frame["travel_control"]
    position = frame["joint_positions"][travel["joint"]]
    # Require at least one subsequent feedback sample with the motor off.
    return (travel["status"] == "arrived" and travel["target_mm"] == target
            and travel["cutoff"]["seconds"] < deadline
            and position["unit"] == "mm" and abs(position["position"] - target) <= tolerance
            and abs(travel["position_mm"] - target) <= tolerance and frame["input_torque_n_mm"] == 0)


def _passed(report):
    return ({row["id"] for row in report["checks"] if row["status"] == "pass"}
            | {f"requirement:{row['id']}" for row in report["requirements"] if row["status"] == "pass"}
            | {f"budget:{row['subject']}:{row['metric']}" for row in report["budgets"] if row["status"] == "pass"})


def check_repair(original, candidate, *, friction_joint=None, replacement=False, retainer=None):
    """Replay the actual GLBs. Never trust a saved preview or promote a build verdict."""
    from tcad.visual_review import playback_frames

    before, after = _read(original), _read(candidate)
    tree, baseline = before
    _, report = after
    preview_hash = physics_identity(True)[0]
    worker_hash = _file_digest(_VIEWER / "inspectionFrames.ts")
    fault = playback_frames(original / BUILD_DIR / "model.glb", [4], forward=True)[0]["transmission"]
    diagnosis = diagnose(fault)
    support = change = retention = sweep = None
    if sum((bool(friction_joint), replacement, bool(retainer))) > 1:
        raise ValueError("Compare only one proposed change at a time")
    if retainer:
        failures = [r for r in diagnose_retention(*before) if r["status"] == "fail"]
        if len(failures) != 1:
            raise ValueError("Expected one confirmed retention failure")
        row = failures[0]
        allowed = {row["fixed"]}
        # The keeper may rotate on the shaft carrying the hinge journal.
        for shaft in tree.spec.shaft_network.shafts:
            if row["fixed"] in shaft.pieces:
                allowed.update(shaft.pieces)
        if retainer not in allowed:
            raise ValueError("Retainer must be the guide, fixed support or a piece on its shaft")
        _same_job(before, after, retainer)
        retention = verify_retention(before, after, row["check_id"])
        sweep = "motion:" + row["joint"]
    elif replacement or friction_joint:
        change = _parameter_change(before, after, diagnosis["diagnosis"], friction_joint, replacement)
    else:
        support, sweep = _support(tree, baseline, fault["travel_control"])
        _same_job(before, after, support)
    outward, back = (f["transmission"] for f in playback_frames(
        candidate / BUILD_DIR / "model.glb", [4, 8], round_trip=True))
    if (stale(load_design(original), baseline) or stale(load_design(candidate), report)
            or preview_hash != physics_identity(True)[0]
            or worker_hash != _file_digest(_VIEWER / "inspectionFrames.ts")):
        raise ValueError("Inputs or solver changed during replay")

    control = tree.spec.shaft_network.travel_control
    low, high = next(c.slide.range_mm for c in tree.spec.connections if c.id == control.joint)
    target = fault["travel_control"]["target_mm"]
    if target not in (low, high):
        raise ValueError("Unexpected travel target")
    opposite = low if target == high else high
    missing = sorted((_passed(baseline) | ({sweep} if sweep else set())) - _passed(report))
    reasons = list(retention["reasons"]) if retention else []
    if verification_status(report) == "failed" or missing:
        reasons.append("The new build still fails or lost checks")
    if not _arrived(outward, target, control.endpoint_tolerance_mm, 4):
        reasons.append("No confirmed unpowered reading at the outward endpoint by 4 s")
    elif not _arrived(back, opposite, control.endpoint_tolerance_mm, 8):
        reasons.append("No confirmed unpowered reading at the opposite endpoint by 8 s")
    return dict(recovered=not reasons, reasons=reasons, engineering_verification=False,
                parameter_change=change, retainer=retainer, retention=retention,
                original_requirements_sha256=baseline["requirements_sha256"],
                same_requirements=baseline["requirements_sha256"] == report["requirements_sha256"],
                support=support, motion_check=sweep, missing_passes=missing,
                requirements_sha256=report["requirements_sha256"], preview_sha256=preview_hash,
                worker_sha256=worker_hash, original_model_sha256=baseline["model_sha256"],
                candidate_model_sha256=report["model_sha256"], verdict=verification_status(report),
                original=diagnosis, outward=diagnose(outward),
                reverse=diagnose(back) if outward["travel_control"]["status"] == "arrived" else None)
