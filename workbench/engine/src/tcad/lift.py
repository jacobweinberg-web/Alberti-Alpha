"""Optional headless adapter to the viewer's fixed-step Rapier model, over the `alberti.lift` protocol.

The request says what is asked in which units, frame and sampling, and names the model by its bytes.
The worker echoes what it ran and with what solver. Anything that does not match what was asked, or
that no piece of the model could physically do, is not checked rather than passed or failed.
"""

import contextlib
import hashlib
import json
import math
import os
import shutil
import signal
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
from decimal import Decimal
from pathlib import Path
from typing import Literal

from pydantic import Field, FiniteFloat, ValidationError

from tcad.calibration_evidence import supply_gap
from tcad.schema import DesignTree, HoldScenario, Requirement, Strict

_VIEWER = Path(__file__).resolve().parents[4] / "packages/workbench-viewer/src"
_RUNNER = _VIEWER / "lift.ts"
_PROTOCOL = _VIEWER / "protocol.json"
# What this adapter means by every number it sends and reads, whatever the shared constants say.
_SPEAKS = "alberti.lift/4"
_UNITS = {"length": "mm", "mass": "g", "angle": "deg", "time": "s"}
_FRAME = "design, Z up"
_TIMEOUT_S = 30


class Measurement(Strict):
    peak_mm: float = Field(allow_inf_nan=False)
    final_mm: float = Field(allow_inf_nan=False)
    peak_step: int
    mass_g: float = Field(allow_inf_nan=False)


class BaseTilt(Strict):
    max_deg: float = Field(ge=0, le=180, allow_inf_nan=False)
    max_step: int = Field(ge=0)
    final_deg: float = Field(ge=0, le=180, allow_inf_nan=False)


class PeakMeasurement(Measurement):
    base_tilt: BaseTilt | None


class HoldMeasurement(Measurement):
    min_hold_mm: float = Field(allow_inf_nan=False)
    max_tilt_deg: float = Field(allow_inf_nan=False)
    max_base_tilt_deg: float = Field(allow_inf_nan=False)
    max_lateral_mm: float = Field(ge=0, allow_inf_nan=False)
    max_base_slip_mm: float = Field(ge=0, allow_inf_nan=False)
    max_rotation_deg: float = Field(ge=0, le=180, allow_inf_nan=False)
    max_base_rotation_deg: float = Field(ge=0, le=180, allow_inf_nan=False)
    max_hold_speed_mm_s: float = Field(ge=0, allow_inf_nan=False)
    max_hold_spin_deg_s: float = Field(ge=0, allow_inf_nan=False)
    max_support_slip_mm: float | None = Field(ge=0, allow_inf_nan=False)
    unsupported_steps: int | None = Field(ge=0)


class Sampling(Strict):
    step_hz: int
    steps: int
    hold_steps: int
    steps_run: int


class Scenario(Strict):
    kind: Literal["lift", "hold", "configured_lift", "configured_hold"]
    piece: str


class ModelEcho(Strict):
    sha256: str


class ExcludedContact(Strict):
    a: str | None
    b: str | None
    overlap_mm: float = Field(gt=0, allow_inf_nan=False)


class Solver(Strict):
    excluded_contacts: list[ExcludedContact]
    name: str
    version: str
    node: str
    platform: str
    parameters: dict[str, float]


class Response(Strict):
    protocol: str
    model: ModelEcho
    units: dict[str, str]
    frame: str
    sampling: Sampling
    scenario: Scenario
    solver: Solver
    measurements: HoldMeasurement | PeakMeasurement
    rise_samples_mm: list[tuple[int, FiniteFloat]] | None = Field(default=None, min_length=2, max_length=99)


def _stop(process: subprocess.Popen) -> None:
    """Stops the worker and whatever it started: `vp exec` runs Node as a child of its own."""
    with contextlib.suppress(OSError):
        if sys.platform == "win32":
            subprocess.run(["taskkill", "/F", "/T", "/PID", str(process.pid)], capture_output=True, check=False)
        else:
            os.killpg(process.pid, signal.SIGKILL)
    process.kill()
    try:
        # Rebuild already closed stdin. On POSIX communicate() would flush the
        # closed pipe, replacing the piece's timeout with an internal error.
        if process.stdout is None and process.stderr is None:
            process.wait(timeout=5)
        else:
            process.communicate(timeout=5)
    except subprocess.TimeoutExpired:
        pass


def _run_worker(request: dict) -> bytes:
    vp, node = shutil.which("vp"), shutil.which("node")
    commands = [command for command in ([vp, "exec", "node"] if vp else None, [node] if node else None) if command]
    if not _RUNNER.is_file() or not commands:
        raise ValueError("lift simulation needs the viewer checkout and Node with TypeScript support")
    reason = "check Node and viewer dependencies"
    for command in commands:
        try:
            process = subprocess.Popen(
                [*command, str(_RUNNER), "--trace"], cwd=_RUNNER.parent, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.PIPE, start_new_session=sys.platform != "win32",
            )
        except OSError as error:
            reason = f"cannot start {Path(command[0]).name}: {error.strerror}"
            continue
        try:
            stdout, stderr = process.communicate(json.dumps(request).encode(), timeout=_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            _stop(process)
            raise ValueError(f"lift simulation took longer than {_TIMEOUT_S} s") from None
        if not process.returncode:
            return stdout
        refusal = next((line for line in stderr.decode(errors="replace").splitlines() if line.startswith("Error:")), None)
        if refusal:
            raise ValueError(f"lift simulation unavailable: {refusal[:200]}")
    raise ValueError(f"lift simulation unavailable: {reason}")


def _measure(data: bytes, model: Path, piece: str, steps: int, hold_steps: int, step_hz: int, shared: dict, configured: bool = False) -> Response:
    asked = {
        "protocol": _SPEAKS,
        "model": {"sha256": hashlib.sha256(data).hexdigest()},
        "units": _UNITS,
        "frame": _FRAME,
        "sampling": {"step_hz": step_hz, "steps": steps, "hold_steps": hold_steps},
        "scenario": {"kind": ("configured_" if configured else "") + ("hold" if hold_steps else "lift"), "piece": piece},
    }
    request = {**asked, "model": {"path": str(model), **asked["model"]}}
    try:
        response = Response.model_validate_json(_run_worker(request), strict=True)
    except ValidationError as error:
        first = error.errors()[0]
        where = ".".join(str(part) for part in first["loc"])
        raise ValueError(f"protocol mismatch: the answer is not {_SPEAKS} ({where}: {first['msg']})") from None
    answered = response.model_dump(include=set(asked))
    del answered["sampling"]["steps_run"]
    for key, value in asked.items():
        if answered[key] != value:
            raise ValueError(f"protocol mismatch: {key} asked {json.dumps(value)}, answered {json.dumps(answered[key])}")
    for group in ("controller", "numerics", "versions"):
        expected = shared.get(group)
        if not isinstance(expected, dict) or not expected:
            raise ValueError(f"protocol mismatch: missing {group} settings")
        for key, value in expected.items():
            if response.solver.parameters.get(key) != value:
                raise ValueError(f"protocol mismatch: unexpected {group} setting {key}")
    for key in ("gravity_m_s2", "min_sweep_s"):
        if response.solver.parameters.get(key) != shared[key]:
            raise ValueError(f"protocol mismatch: unexpected {key}")
    if response.solver.parameters.get("substeps_per_tick") not in range(1, 33):
        raise ValueError("protocol mismatch: invalid integration substeps")
    if response.sampling.steps_run != steps + hold_steps:
        raise ValueError(f"protocol mismatch: ran {response.sampling.steps_run} steps, asked {steps + hold_steps}")
    if isinstance(response.measurements, HoldMeasurement) != bool(hold_steps):
        raise ValueError("protocol mismatch: measurements do not fit the scenario")
    samples = response.rise_samples_mm
    if samples is not None:
        result = response.measurements
        heights = dict(samples)
        if ([step for step, _ in samples] != sorted(heights) or samples[0] != (0, 0)
                or samples[-1] != (steps + hold_steps, result.final_mm) or steps not in heights
                or heights.get(result.peak_step) != result.peak_mm
                or max(mm for step, mm in samples if step <= steps) != result.peak_mm
                or (isinstance(result, HoldMeasurement)
                    and min(mm for step, mm in samples if step >= steps) != result.min_hold_mm)):
            raise ValueError("protocol mismatch: rise samples do not match the scored trial")
    return response


def _document(data: bytes) -> dict:
    magic, _, _, length, kind = struct.unpack_from("<4sIII4s", data)
    if magic != b"glTF" or kind != b"JSON":
        raise ValueError("model.glb is not a binary glTF")
    return json.loads(data[20 : 20 + length])


def _bounds(document: dict, piece: str) -> tuple[float | None, float]:
    """The payload's mass, and how far any point of the model could move: every piece's own size
    end to end plus every slide's travel. A measured rise beyond that is not physical."""
    nodes, meshes, accessors = document["nodes"], document["meshes"], document["accessors"]
    joints = document["asset"]["extras"]["joints"]
    reach = sum(joint["range"][1] - joint["range"][0] for joint in joints if joint["kind"] == "slide")
    mass = None
    for node in (nodes[index] for index in nodes[0]["children"]):
        if node["extras"]["subsystem"] == piece:
            mass = node["extras"]["mass_g"]
        boxes = [accessors[meshes[nodes[face]["mesh"]]["primitives"][0]["attributes"]["POSITION"]]
                 for face in node.get("children", []) if "hardware" not in nodes[face].get("extras", {})]
        if boxes:
            reach += math.dist([min(box["min"][axis] for box in boxes) for axis in range(3)],
                               [max(box["max"][axis] for box in boxes) for axis in range(3)])
    return mass, reach


def _implausible(result: Measurement, steps: int, mass: float | None, reach: float, hold_s: float) -> str | None:
    lengths = {"peak_mm": result.peak_mm, "final_mm": result.final_mm}
    if isinstance(result, HoldMeasurement):
        lengths["min_hold_mm"] = result.min_hold_mm
        for name, rotation in (("max_tilt_deg", result.max_rotation_deg),
                               ("max_base_tilt_deg", result.max_base_rotation_deg)):
            if not 0 <= getattr(result, name) <= 180:
                return f"{name} {getattr(result, name):g} is outside 0 to 180"
            # Tilt uses the transformed vertical, full rotation uses a quaternion.
            if getattr(result, name) > rotation + 1e-4:
                return f"{name} exceeds the full rotation"
        if result.min_hold_mm > min(result.peak_mm, result.final_mm):
            return "the held minimum is above the peak or final rise"
        # The hold starts at the deadline. If the peak came earlier, the starting
        # height is unknown and only the travel from the minimum to the end is certain.
        travel = result.final_mm - result.min_hold_mm
        if result.peak_step == steps:
            travel += result.peak_mm - result.min_hold_mm
        if travel > result.max_hold_speed_mm_s * hold_s + 1e-6:
            return "hold displacement exceeds the distance possible at the reported maximum speed"
    elif result.final_mm > result.peak_mm:
        return "the final rise is above the peak"
    elif result.peak_step == steps and result.final_mm != result.peak_mm:
        return "a peak on the final sample must equal the final rise"
    if isinstance(result, PeakMeasurement) and result.base_tilt is not None:
        tilt = result.base_tilt
        if (tilt.max_step > steps or (tilt.max_step == 0) != (tilt.max_deg == 0)
                or tilt.final_deg > tilt.max_deg or (tilt.max_step == steps and tilt.final_deg != tilt.max_deg)):
            return "base tilt peak conflicts with the simulated time window or final tilt"
    if (result.peak_step == 0) != (result.peak_mm == 0):
        return "the initial sample has zero displacement and is the first peak at zero"
    for name, value in lengths.items():
        if abs(value) > reach:
            return f"{name} {value:g} is beyond the {reach:.0f} mm any point of the model could move"
    if result.peak_mm < 0 or not 0 <= result.peak_step <= steps:
        return "the peak is below the start or outside the deadline"
    if mass is None or not math.isclose(result.mass_g, mass, rel_tol=1e-9):
        return f"mass_g {result.mass_g:g} is not the model's {mass}"
    return None


def _resting(tree: DesignTree, joints: list[dict], piece: str) -> list[tuple[str, str]]:
    """Joins with no joint and no screws between the payload and each drive that moves it, which
    the simulation holds as fixed though the pieces only rest there."""
    found: list[tuple[str, str]] = []
    for joint in joints:
        if joint.get("drive") is None or piece not in joint["moves"]:
            continue
        came: dict = {piece: None}
        queue = [piece]
        for here in queue:
            for connection in tree.spec.connections:
                if here in connection.pieces:
                    other = connection.pieces[connection.pieces.index(here) - 1]
                    if other in joint["moves"] and other not in came:
                        came[other] = (here, connection)
                        queue.append(other)
        path, here = [], joint["piece"]
        while came.get(here):
            here, connection = came[here]
            path.append(connection)
        for connection in reversed(path):
            if not (connection.hinge or connection.slide or connection.fasten or connection.contact) and connection.pieces not in found:
                found.append(connection.pieces)
    return found


_HEIGHT_TOLERANCE_MM = 1.0  # Same diagnostic threshold as the arm accuracy grid.


def check_lift(tree: DesignTree, requirement: Requirement, model: Path) -> tuple[dict, str | None]:
    configured = bool(tree.spec.simulation_inputs())
    primary, question = _rates(tree, requirement, model, configured)
    primary["execution"] = "configured" if configured else "benchmark"
    if configured:
        benchmark, _ = _rates(tree, requirement, model, False)
        primary["benchmark"] = benchmark
        external = bool(tree.spec.simulation_forces or tree.spec.simulation_torques)
        primary["external_loads"] = external
        primary["detail"] = ("Configured playback with external loads. No self-powered claim. " if external else "Configured playback: ") + primary["detail"]
        if missing := supply_gap(tree):
            primary["detail"] += " " + missing
    elif primary["status"] == "pass":
        primary["detail"] = "Ideal drive benchmark only: " + primary["detail"]
    if primary["status"] != "pass":
        return primary, question
    probes = []
    primary["input_sensitivity"] = probes
    try:
        data = model.read_bytes()
        if hashlib.sha256(data).hexdigest() != primary["model_sha256"]:
            raise ValueError("model changed after the nominal run")
        for field, factor in (("speed", 0.9), ("surface_friction", 0.8)):
            variant = _variant(tree, data, field, factor)
            if variant is None:
                continue
            changed, glb, inputs = variant
            with TemporaryDirectory(prefix="tcad-probe-") as folder:
                path = Path(folder) / "model.glb"
                path.write_bytes(glb)
                result, _ = _rates(changed, requirement, path, configured)
            probes.append({
                "parameter": field, "factor": factor, "inputs": inputs,
                "status": result["status"], "value": result.get("value"),
                "detail": result["detail"], "criteria": result.get("criteria"),
                "model_sha256": result.get("model_sha256"),
                "height_sensitivity": result.get("height_sensitivity"),
            })
    except (OSError, ValueError, LookupError, TypeError, struct.error) as error:
        probes.append({"parameter": "inputs", "status": "not_checked", "detail": str(error)[:200]})
    return primary, question


def _variant(tree: DesignTree, data: bytes, field: str, factor: float):
    """Change only the glTF JSON chunk, keeping buffer offsets and the source build intact."""
    document = _document(data)
    inputs = {}
    if field == "speed":
        for joint in document["asset"]["extras"]["joints"]:
            if joint.get("drive") and joint.get("speed"):
                inputs[joint["id"]] = joint["speed"]
                joint["speed"] *= factor
    else:
        surfaces = {key for c in tree.spec.connections if c.contact for key in (c.moving, c.still)}
        if not surfaces:
            return None
        tree = tree.model_copy(deep=True)
        nodes = tree.by_id()
        for node in document["nodes"]:
            extras = node.get("extras", {})
            key = extras.get("subsystem")
            if key in surfaces:
                original = extras.get(field, 0.5)
                if original:
                    inputs[key] = original
                    extras[field] = original * factor
                    nodes[key].spec.surface_friction = extras[field]
    if not inputs:
        return None
    tail = data[20 + struct.unpack_from("<I", data, 12)[0]:]
    chunk = json.dumps(document, separators=(",", ":"), allow_nan=False).encode()
    chunk += b" " * (-len(chunk) % 4)
    header = struct.pack("<4sIII4s", b"glTF", 2, 20 + len(chunk) + len(tail), len(chunk), b"JSON")
    return tree, header + chunk + tail, inputs


def _rates(tree: DesignTree, requirement: Requirement, model: Path, configured: bool = False) -> tuple[dict, str | None]:
    """The requirement's row, and an open question when the result rests on pieces held as fixed
    that are only resting."""
    primary, question = _trial(tree, requirement, model, 1, configured)
    if primary["status"] == "not_checked":
        return primary, question
    refined, _ = _trial(tree, requirement, model, 2, configured)
    primary["refinement"] = {k: refined[k] for k in (
        "step_hz", "steps_run", "measurement", "criteria", "status", "detail", "solver", "model_sha256", "timeline"
    ) if k in refined}
    reason = None
    if refined["status"] == "not_checked":
        reason = "refinement unavailable: " + refined["detail"]
    elif refined["model_sha256"] != primary["model_sha256"]:
        reason = "model changed between trials"
    else:
        heights = [primary["value"], refined["value"]]
        for trial in (primary, refined):
            heights.extend(trial.get("constraint_heights_mm", []))
        delta = max(heights) - min(heights)
        primary["height_sensitivity"] = {
            "delta_mm": delta, "tolerance_mm": _HEIGHT_TOLERANCE_MM,
            "within_tolerance": delta <= _HEIGHT_TOLERANCE_MM,
        }
        if refined["status"] != primary["status"] or refined.get("criteria") != primary.get("criteria"):
            reason = (f"criteria disagree at {primary['step_hz']} and {refined['step_hz']} Hz "
                      f"({primary['value']:.2f} and {refined['value']:.2f} mm)")
        elif primary["status"] == "pass" and min(heights) < requirement.min:
            reason = "A constraint refinement falls below the required height"
        elif delta > _HEIGHT_TOLERANCE_MM:
            source = "across rates and constraint passes" if len(heights) > 2 else "between rates"
            warning = (f"Height varies by {delta:.3f} mm {source}, "
                       f"above the {_HEIGHT_TOLERANCE_MM:g} mm tolerance")
            if primary["status"] == "pass":
                reason = warning
            else:
                primary["detail"] += ". " + warning
        for field in ("max_base_slip_mm", "max_support_slip_mm"):
            if field not in primary.get("criteria", {}) or reason or primary["status"] != "pass":
                continue
            slip_delta = abs(primary["measurement"][field] - refined["measurement"][field])
            if slip_delta > _HEIGHT_TOLERANCE_MM:
                reason = f"{field} varies by {slip_delta:.3f} mm between rates, above the {_HEIGHT_TOLERANCE_MM:g} mm tolerance"
    primary["numerical_check"] = "uncertain" if reason else "criteria_agree"
    if reason and primary["status"] == refined["status"] == "fail" and primary["model_sha256"] == refined["model_sha256"]:
        # Independent violations still disqualify a hold even when height is unresolved.
        common = [k for k, met in primary.get("criteria", {}).items() if not met and not refined["criteria"][k]]
        if common:
            primary["detail"] = reason + ". Failed at both rates: " + ", ".join(common)
            primary["value"] = None
            return primary, question
    if reason:
        primary.update(status="not_checked", value=None, detail=reason)
    elif primary["status"] == "pass" and any(t["solver"]["excluded_contacts"] for t in (primary, refined)):
        primary.update(status="not_checked", value=None,
                       detail="Collision contacts were excluded during simulation. Resolve initial overlaps "
                              "before accepting the lift. See solver.excluded_contacts at both rates.")
    return primary, question


def _trial(tree: DesignTree, requirement: Requirement, model: Path, factor: int, configured: bool = False) -> tuple[dict, str | None]:
    scenario = requirement.scenario
    assert scenario is not None and requirement.min is not None
    row = {**requirement.model_dump(exclude_none=True), "value": None, "status": "not_checked"}
    try:
        shared = json.loads(_PROTOCOL.read_text(encoding="utf-8"))
        step_hz, max_steps = int(shared["step_hz"]), int(shared["max_steps"])
        gravity, sweep = float(shared["gravity_m_s2"]), float(shared["min_sweep_s"])
    except (OSError, ValueError, KeyError, TypeError):
        return {**row, "detail": "lift simulation needs the viewer checkout and its protocol.json"}, None
    if shared.get("protocol") != _SPEAKS:
        return {**row, "detail": f"protocol mismatch: the viewer speaks {shared.get('protocol')}, the engine {_SPEAKS}"}, None
    step_hz *= factor
    max_steps *= factor
    deadline = Decimal(str(scenario.within_s)) * step_hz
    steps = math.floor(deadline)
    hold_steps = 0
    row.update({
        "steps": steps,
        "assumptions": [
            f"From rest under {gravity:g} m/s2 gravity, ideal benchmark drive cycle with at least {sweep:g} s per sweep.",
            "World Z displacement of the modeled piece's centre of mass. Peak only. Unmounted base tilt is sampled from launch to deadline.",
            "CAD inertia assumes uniform mass distribution within each solid. Approximate hull contacts, no strength test.",
            "Linear drive v1 assumes stall effort at rest and zero motoring effort at the stated no-load speed. "
            "Braking is capped at stall. These are estimates without measured curves, thermal or supply limits.",
            "Specified joint resistance uses Coulomb friction and viscous damping. Free joints without resistance or a bearing use fixed damping.",
            "Loose payloads use hulls. Contact friction averages both surfaces (default 0.5 each). Vertical load estimates follow support impulses from the previous step. Other resting pieces move as if fixed.",
        ],
    })
    if configured:
        row["assumptions"][3] = "Drive and power models are estimates. Missing electrical and thermal settings impose no limits."
    if isinstance(scenario, HoldScenario):
        # Include every step from the last tick before the deadline to the first tick
        # at or beyond its end, even when the requested times fall between ticks.
        hold_steps = math.ceil(deadline + Decimal(str(scenario.hold_s)) * step_hz) - steps
        if hold_steps > max_steps:
            return {**row, "detail": f"rounded hold window exceeds {max_steps / step_hz:g} seconds"}, None
        row["hold_steps"] = hold_steps
        row["assumptions"][:2] = [
            "Drive toward upper stops from rest and hold. Height is world Z change of the piece centre of mass.",
            "Tilt measures rotation of the initial vertical over the full run. Rotation includes yaw.",
            "Lateral travel uses world XY from the initial centres of mass. Hold speed and spin use consecutive hold samples.",
            "Support slip includes separation from the initial support-relative position. Contact requires upward impulse at each sampled tick.",
            "No added motor geometry, grip or liquid model.",
        ]
    if configured:
        row["assumptions"][0] = "As built from rest with embedded controllers, loads and supply settings. Uncommanded joints remain passive."
        if (tree.spec.simulation_forces or tree.spec.simulation_torques) and not scenario.allow_external_loads:
            return {**row, "detail": "Remove external forces and torques or explicitly permit them with scenario.allow_external_loads for an externally loaded trial."}, None
    if tree.spec.transmission or tree.spec.shaft_network:
        return {**row, "detail": "Transmission playback does not verify loaded lift."}, None
    if tree.spec.gear_train and tree.spec.gear_train.coupling:
        return {**row, "detail": "Coupled gear playback does not verify loaded lift or tooth contact."}, None
    if any(joint and joint.load for c in tree.spec.connections for joint in (c.hinge, c.slide)):
        return {**row, "detail": "Attached point masses are preview-only. Model the payload as a piece for lift scoring."}, None
    for connection in tree.spec.connections:
        joint = connection.hinge or connection.slide
        if joint and joint.working:
            return {**row, "detail": f"working load on {connection.id} is not simulated in lift trials"}, None
    if not steps:
        return {**row, "detail": "deadline shorter than one physics step"}, None
    try:
        data = model.read_bytes()
        document = _document(data)
        extras = document["asset"]["extras"]
        if extras.get("mounted") != tree.spec.mounted:
            return {**row, "detail": "base support differs between design and model"}, None
        actual_inputs = {k: v for k, v in extras.items() if k.startswith("simulation_")}
        if actual_inputs != tree.spec.simulation_inputs():
            return {**row, "detail": "simulation inputs differ between design and model"}, None
        proxies = [n["extras"]["subsystem"] for n in document["nodes"] if "collision_hulls_mm" in n.get("extras", {})]
        if proxies:
            row["assumptions"].append("Design-supplied convex collision proxies for " + ", ".join(proxies)
                                      + ". Coverage of the CAD solids is not verified.")
        expected = {c.moving: c.still for c in tree.spec.connections if c.contact}
        actual = {n["extras"]["subsystem"]: n["extras"].get("support_id")
                  for n in document["nodes"] if n.get("extras", {}).get("contact") is True}
        loose = scenario.piece in expected
        if isinstance(scenario, HoldScenario) and (scenario.require_contact or scenario.max_support_slip_mm is not None) and not loose:
            return {**row, "detail": "support checks need a contact payload"}, None
        if actual != expected:
            return {**row, "detail": "payload contact differs between design and model"}, None
        mass, reach = _bounds(document, scenario.piece)
        joints = document["asset"]["extras"]["joints"]
        # Mirror the viewer's powered-chain rule. Fast slides may require more substeps.
        coupled = any(
            j["kind"] == "hinge" and j.get("drive") is not None
            and any(other is not j and other["piece"] in j["moves"] for other in joints)
            for j in joints
        )
        bearings = {c.id: c.hinge.bearing.model_dump() for c in tree.spec.connections if c.hinge and c.hinge.bearing}
        if bearings != {j["id"]: j["bearing"] for j in joints if "bearing" in j}:
            return {**row, "detail": "bearing differs between design and model"}, None
        surfaces = {n.spec.id: n.spec.surface_friction for n in tree.walk() if n.spec.surface_friction is not None}
        if surfaces != {n["extras"]["subsystem"]: n["extras"]["surface_friction"]
                        for n in document["nodes"] if "surface_friction" in n.get("extras", {})}:
            return {**row, "detail": "surface friction differs between design and model"}, None
        if bearings:
            row["assumptions"].append(
                "Bearing drag uses radial weight only. Shaft tilt and runout are geometric bounds in solver.parameters. "
                "Clearance does not move the hinge."
            )
        gaps = {}
        resistance = {}
        for c in tree.spec.connections:
            if c.hinge:
                pair = (c.hinge.friction_n_mm, c.hinge.damping_n_mm_s_per_rad)
            elif c.slide:
                pair = (c.slide.friction_n, c.slide.damping_n_s_per_mm)
            else:
                continue
            if pair != (None, None):
                resistance[c.id] = pair
            if c.hinge and c.hinge.backlash_deg:
                gaps[c.id] = c.hinge.backlash_deg
            if c.slide and c.slide.backlash_mm:
                gaps[c.id] = c.slide.backlash_mm
        exported = {j["id"]: (j.get("friction"), j.get("damping")) for j in joints
                    if j.get("friction") is not None or j.get("damping") is not None}
        if resistance != exported:
            return {**row, "detail": "joint resistance differs between design and model"}, None
        if gaps != {j["id"]: j["backlash"] for j in joints if j.get("backlash")}:
            return {**row, "detail": "drive backlash differs between design and model"}, None
        if gaps:
            row["assumptions"].append(
                "Backlash starts centered. The unloaded drive crosses the gap at no-load speed. "
                "Engagement is sampled once per physics step without tooth impact or shaft inertia."
            )
    except (OSError, ValueError, LookupError, TypeError, struct.error) as error:
        return {**row, "detail": f"model.glb is not readable: {str(error)[:200]}"}, None
    try:
        response = _measure(data, model, scenario.piece, steps, hold_steps, step_hz, shared, configured)
        if coupled:
            settings = shared["numerics"]
            # Both worker trials need the primary subdivision so that the
            # 2x sample rate also refines the actual integration step.
            hz = settings["chain_min_hz" if tree.spec.mounted else "free_chain_min_hz"]
            minimum = max(settings["chain_substeps"], math.ceil(hz / shared["step_hz"]))
            if response.solver.parameters["substeps_per_tick"] < minimum:
                raise ValueError("protocol mismatch: too few integration substeps for coupled joints")
            if not tree.spec.mounted:
                probes = [response.solver.parameters.get(f"height_pgs_{passes}_mm") for passes in (4, 16)]
                if any(h is None or not math.isfinite(h) for h in probes):
                    raise ValueError("protocol mismatch: missing constraint refinement heights")
                row["constraint_heights_mm"] = probes
    except (OSError, ValueError) as error:
        return {**row, "detail": str(error)[:300]}, None
    result = response.measurements
    if isinstance(result, HoldMeasurement):
        if ((result.unsupported_steps is not None) != loose or (result.max_support_slip_mm is not None) != loose
                or (result.unsupported_steps or 0) > steps + hold_steps):
            return {**row, "detail": "protocol mismatch: inconsistent support measurements"}, None
    implausible = _implausible(result, steps, mass, reach, hold_steps / step_hz)
    if implausible:
        return {**row, "detail": f"implausible measurement: {implausible}"}, None
    ran = {
        **row, "protocol": response.protocol, "model_sha256": response.model.sha256, "solver": response.solver.model_dump(),
        "step_hz": response.sampling.step_hz, "steps_run": response.sampling.steps_run, "measurement": result.model_dump(),
    }
    if response.rise_samples_mm is not None:
        ran["timeline"] = {"deadline_step": steps, "rise_samples_mm": response.model_dump(mode="json")["rise_samples_mm"]}
    if response.solver.excluded_contacts:
        ran["assumptions"].append(
            "Initially overlapping collision shapes are excluded for the full run. "
            "See solver.excluded_contacts for pairs and approximate initial overlap in mm."
        )
    resting = _resting(tree, joints, scenario.piece)
    open_ = None if not resting else (
        "In the lift simulation " + ", and ".join(f"{a} is held fixed to {b}" for a, b in resting)
        + ", though nothing fastens them; whether they stay put while it moves is not checked."
    )
    if any(c.contact and c.moving == scenario.piece for c in tree.spec.connections):
        note = f"{scenario.piece} rests on its support by contact alone. Verify retention and surface friction physically."
        open_ = f"{open_} {note}" if open_ else note
    if isinstance(result, HoldMeasurement):
        assert isinstance(scenario, HoldScenario)
        limits = {
            "mass_g": result.mass_g >= scenario.min_mass_g,
            "min_hold_mm": result.min_hold_mm >= requirement.min,
            "max_tilt_deg": result.max_tilt_deg <= scenario.max_tilt_deg,
            "max_base_tilt_deg": result.max_base_tilt_deg <= scenario.max_base_tilt_deg,
        }
        for key in ("max_lateral_mm", "max_base_slip_mm", "max_rotation_deg", "max_base_rotation_deg",
                    "max_hold_speed_mm_s", "max_hold_spin_deg_s", "max_support_slip_mm"):
            limit = getattr(scenario, key)
            if limit is not None:
                limits[key] = getattr(result, key) <= limit
        if scenario.require_contact:
            limits["require_contact"] = result.unsupported_steps == 0
        failed = ", ".join(key for key, met in limits.items() if not met)
        return {
            **ran, "status": "pass" if all(limits.values()) else "fail", "value": result.min_hold_mm, "criteria": limits,
            "detail": (f"simulated minimum rise {result.min_hold_mm:.2f} mm (need {requirement.min:g}) "
                       f"for {scenario.hold_s:g} s from {scenario.within_s:g} s, "
                       f"{scenario.piece} {result.mass_g:.2f} g (need {scenario.min_mass_g:g}), "
                       f"tilt {result.max_tilt_deg:.2f} deg (limit {scenario.max_tilt_deg:g}), "
                       f"base tilt {result.max_base_tilt_deg:.2f} deg (limit {scenario.max_base_tilt_deg:g})"
                       + (f". Failed criteria: {failed}" if failed else "")),
        }, open_
    assert isinstance(result, PeakMeasurement)
    limits = {"mass_g": result.mass_g >= scenario.min_mass_g, "peak_mm": result.peak_mm >= requirement.min}
    tilt = result.base_tilt
    limit = scenario.max_base_tilt_deg
    if tilt is None and limit is not None:
        return {**ran, "detail": "Base tilt limit needs a simulated free base"}, open_
    detail = "no free base measurement"
    if tilt is not None:
        detail = (f"peak base tilt {tilt.max_deg:.3f} deg at {tilt.max_step / step_hz:.4f} s "
                  f"(final {tilt.final_deg:.3f} deg)")
        if limit is not None:
            limits["max_base_tilt_deg"] = tilt.max_deg <= limit
            detail += f", limit {limit:g} deg"
        else:
            detail += ", no tilt limit"
    return {
        **ran, "status": "pass" if all(limits.values()) else "fail", "value": result.peak_mm, "criteria": limits,
        "detail": (f"simulated peak {result.peak_mm:.2f} mm at {result.peak_step / response.sampling.step_hz:.4f} s "
                   f"(need {requirement.min:g} mm by {scenario.within_s:g} s), "
                   f"{scenario.piece} {result.mass_g:.2f} g (need {scenario.min_mass_g:g} g), "
                   f"ends at {result.final_mm:+.2f} mm, no hold test, {detail}"),
    }, open_
