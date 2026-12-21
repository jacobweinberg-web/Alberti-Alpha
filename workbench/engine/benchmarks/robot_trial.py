"""Independent geometry and playback gates for the two-piece robot brief."""

import hashlib
import json
import shutil
import subprocess

import numpy as np
from build123d import Pos, Rot

from tcad.inspection_views import render_pose, render_side_section
from tcad.lift import _VIEWER
from tcad.pipeline import _INTERFERENCE_TOLERANCE_MM3
from tcad.provenance import physics_identity
from tcad.retention_repair import diagnose_retention

from neck_geometry import journal

TORQUES = [
    dict(piece="head", torque_n_mm=[0, 0, 6], start_s=0, duration_s=.4),
    dict(piece="head", torque_n_mm=[0, 0, -6], start_s=.5, duration_s=.5),
]
WORKER = _VIEWER / "torqueTrial.ts"


def _run_trial(glb):
    vp, node = shutil.which("vp"), shutil.which("node")
    errors = []
    for command in ([[vp, "exec", "node"]] if vp else []) + ([[node]] if node else []):
        try:
            with glb.open("rb") as stream:
                proc = subprocess.run([*command, str(WORKER)], cwd=_VIEWER, stdin=stream,
                                      capture_output=True, timeout=30)
            result = json.loads(proc.stdout)
        except (OSError, subprocess.SubprocessError, ValueError) as exc:
            errors.append(str(exc))
            continue
        if proc.returncode or "error" in result:
            raise ValueError(result.get("error", "Torque simulation failed"))
        return result
    raise ValueError("Cannot run torque trial. Check Node and viewer dependencies. " + " ".join(errors))


def _poses(frames, piece):
    matrices = np.array([frame["transforms"][piece] for frame in frames], dtype=float)
    if matrices.shape != (len(frames), 16) or not np.isfinite(matrices).all():
        raise ValueError(f"Invalid transforms for {piece}")
    return matrices.reshape(-1, 4, 4).transpose(0, 2, 1)


def _yaw(rotations):
    return np.degrees(np.arctan2(rotations[:, 1, 0], rotations[:, 0, 0]))


def analyze(run, hinge, direction):
    """Measure turn from the two world poses, independently of the solver's joint reading."""
    frames, hz = run["frames"], run["hz"]
    if hz not in (240, 960) or len(frames) != hz + 1:
        raise ValueError("Expected a complete one-second robot trace")
    head, base = _poses(frames, "head"), _poses(frames, "base")
    rel = base[:, :3, :3].transpose(0, 2, 1) @ head[:, :3, :3]
    turn = _yaw(rel)
    pivot = np.array([*hinge["origin_mm"], 1])
    anchors = base @ pivot
    split = np.linalg.norm(head @ pivot - anchors, axis=1)
    drift = np.linalg.norm(anchors - pivot, axis=1)
    tilt = np.degrees(np.arccos(np.clip(base[:, 2, 2], -1, 1)))
    angles, work = np.array([(f["angle"], f["work"]) for f in frames], dtype=float).T
    if not np.isfinite([angles, work]).all():
        raise ValueError("Invalid angle or work in trace")
    error = np.abs(turn - angles * hinge["axis"][2])
    pause = turn[2 * hz // 5:hz // 2 + 1]
    # External torque does work on the head in the world frame, including base recoil.
    delta = np.diff(np.unwrap(np.radians(_yaw(head))))
    torque = .006 * direction * np.repeat([1, 0, -1], [2 * hz // 5, hz // 10, hz // 2])
    predicted = np.cumsum(np.maximum(torque * delta, 0))
    work_error = np.max(np.abs(work[1:] - predicted))
    # A yaw impulse on a loose circular base is allowed. Translation, tilt and a
    # disconnected pivot are separate failure modes, even at a correct final angle.
    seated = (split.max() <= .1 and drift.max() <= 1 and tilt.max() <= 1
              and np.max(np.abs(rel[:, 2, 2] - 1)) <= 1 - np.cos(np.radians(1)))
    valid = (seated and error.max() <= .1 and abs(turn[0]) <= .1
             and np.max(np.abs(turn)) <= 60.1 and work[0] == 0 and np.all(np.diff(work) >= 0)
             and work_error <= .006 * np.radians(1))
    if direction:
        target = ((direction * pause).min() >= 59 and direction * turn[-1] <= -59
                  and work[2 * hz // 5] > 0 and work[-1] > work[hz // 2])
    else:
        target = np.max(np.abs(turn)) <= .1 and work[-1] == 0
    metrics = dict(hz=hz, integration_hz=hz * run["substepsPerTick"],
                   at_400_500_1000_ms_deg=[pause[0], pause[-1], turn[-1]],
                   peak_turn_deg=np.max(np.abs(turn)), peak_readout_error_deg=error.max(),
                   peak_base_yaw_deg=np.max(np.abs(_yaw(base))), peak_tilt_deg=tilt.max(),
                   peak_pivot_drift_mm=drift.max(), peak_anchor_split_mm=split.max(),
                   positive_work_j=work[-1], peak_work_error_j=work_error)
    return bool(valid and target), metrics, turn


def _motion(results, hinge, checks, readings):
    glb = results / "model.glb"
    trace = _run_trial(glb)
    if trace["joint"] != hinge["id"] or trace["torques"] != TORQUES:
        raise ValueError("Playback inputs differ from the benchmark")
    (results / "torque.json").write_text(json.dumps(trace, allow_nan=False), encoding="utf-8")
    readings["viewer_physics_sha256"] = physics_identity(True)[0]
    readings["worker_sha256"] = hashlib.sha256(WORKER.read_bytes()).hexdigest()
    turns = {}
    for mode, direction in (("authored", 1), ("idle", 0), ("reversed", -1), ("refined", 1)):
        checks[mode], readings[mode], turns[mode] = analyze(trace[mode], hinge, direction)
    primary, refined = readings["authored"], readings["refined"]
    if refined["hz"] != 4 * primary["hz"]:
        raise ValueError("Wrong sampling rates for the refinement comparison")
    diff = np.abs(turns["authored"] - turns["refined"][::4])
    readings["peak_refinement_delta_deg"] = diff.max()
    checks["rate_agreement"] = bool(refined["integration_hz"] >= 2 * primary["integration_hz"]
                                    and diff.max() <= 1)
    for ms in (0, 400, 700, 1000):
        frame = trace["authored"]["frames"][ms * primary["hz"] // 1000]
        render_pose(glb, results / f"turn-{ms}.png", frame["transforms"])


def _stop_volumes(parts, x, y, limit):
    volumes = []
    for angle in (-limit, limit):
        posed = Pos(x, y) * Rot(Z=angle) * Pos(-x, -y) * parts["head"]
        overlap = posed & parts["base"]
        volumes.append(overlap.volume if overlap else 0)
    return volumes


def check_robot(tree, built, report, visual, results):
    parts = {key: item.placed() for key, item in built.items()}
    joints = report["joints"]
    hinge = next((j for j in joints if j["kind"] == "hinge" and j["piece"] == "head"), None)
    passed = {c["id"] for c in report["checks"] if c["status"] == "pass"}
    capture = diagnose_retention(tree, report)
    checks = dict(
        build_without_failure=report["verdict"] in ("passed", "incomplete"),
        two_pla_parts=not report["hardware"] and all(
            material.name.strip().upper() == "PLA" and material.density_g_cm3 == 1.24
            for material in (item.node.spec.material for item in built.values())),
        freestanding=tree.spec.mounted is None and "stand" in passed,
        collision_coverage=all(not item.collision_hulls or f"proxy:{key}" in passed
                               for key, item in built.items()),
        vertical_turn=bool(hinge and len(joints) == 1 and hinge["moves"] == ["head"]
                           and abs(hinge["axis"][2]) > .99999 and hinge["range"] == [-60, 60]
                           and hinge["motion"] == "pass"),
        sampled_capture=bool(hinge and len(capture) == 1 and capture[0]["joint"] == hinge["id"]
                             and capture[0]["moving"] == "head" and capture[0]["fixed"] == "base"
                             and capture[0]["status"] == "pass" and capture[0]["target"]
                             and capture[0]["target"]["max_axial_play_mm"] <= .6),
        passive_neck=bool(hinge and str(hinge["hold"] or "free").strip().lower() == "free"
                          and not hinge["drive"] and hinge["effort"] is None
                          and hinge.get("friction") == 2 and hinge.get("damping") in (None, 0)),
        hand_torques=tree.spec.simulation_inputs() == {"simulation_torques": TORQUES},
        playback=visual["playback"] == "sampled",
    )
    checks["post_and_clearance"], readings = journal(parts, hinge)
    readings["retention"] = capture
    checks["solid_stops"] = False
    if hinge:
        x, y, _ = hinge["origin_mm"]
        render_side_section(results / "model.glb", results / "neck-section.png", x)
        readings["stop_endpoint_mm3"] = _stop_volumes(parts, x, y, 60)
        readings["stop_overtravel_mm3"] = _stop_volumes(parts, x, y, 60.25)
        # A single lifted pose helps diagnose an inconclusive pull screen. Only the
        # engine's full set of sampled pulls can satisfy the capture check.
        lifted = (Pos(Z=.61) * parts["head"]) & parts["base"]
        readings["overlap_at_0_61_mm_lift_mm3"] = lifted.volume if lifted else 0
        checks["solid_stops"] = (max(readings["stop_endpoint_mm3"]) <= _INTERFERENCE_TOLERANCE_MM3
                                 < min(readings["stop_overtravel_mm3"]))

    checks["torque_trial"] = False
    if hinge and checks["passive_neck"] and checks["hand_torques"]:
        try:
            _motion(results, hinge, checks, readings)
            checks["torque_trial"] = all(checks[k] for k in ("authored", "idle", "reversed", "refined", "rate_agreement"))
        except (ValueError, KeyError, TypeError) as exc:
            readings["trial_error"] = str(exc)
    else:
        readings["trial_error"] = "The design must supply the specified passive neck and hand torques."
    return checks, readings
