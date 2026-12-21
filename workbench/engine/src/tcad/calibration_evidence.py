"""Measured analogues for design review. No model parameters are inferred here."""

import json
from pathlib import Path

from tcad.schema import Bought, DesignTree, SchemaError, load_subsystem


def evidence_for(tree: DesignTree) -> dict:
    drives = []
    resting = []
    loose = []
    for connection in tree.spec.connections:
        joint = connection.hinge or connection.slide
        if joint and joint.drive:
            drives.append(connection.id)
        if connection.put and not joint and not connection.fasten:
            resting.append(connection.id)
            if connection.contact:
                loose.append(connection.id)

    records = []
    if drives:
        records.append({
            "domain": "drive", "applies_to": drives,
            "source": "https://doi.org/10.17632/2rkpsss6fd.2",
            "scope": "Two A58-555-1280 geared motors lifting 1 to 4 kg at full PWM.",
            "finding": "Speed forecasts using 1 and 2 kg fits missed by over 10% in 10 of 42 "
                       "heavier trials, even with a linear voltage forecast.",
            "limits": "Voltage measured during a lift improves estimates only after the fact. "
                      "These speed errors do not bound stall torque or lift height.",
            "assembly": "At 90% duty, one of 42 heavier lifts exceeded 10% endpoint error "
                        "at both rates. Encoder travel cannot establish load height or slip.",
            "coverage": "At 80% duty, a 1 to 4 kg sweep reduced pooled speed RMS error from "
                        "30.53 to 10.96 rpm on 21 separate heavy trials. One motor worsened. "
                        "At 50% duty, 8 of 20 reserved speeds missed by over 10% despite meeting 40 rpm.",
            "instrument": "Recorded count rates exceed the encoder specification under the published "
                          "x1 setup. Check speed and travel against an independent instrument.",
            "startup": "Allowing delayed pickup reduced mean endpoint error at 50% duty from "
                       "12.99% to 6.52% but increased it at 80% from 2.75% to 2.92%. "
                       "These are encoder estimates at 240 Hz. Pickup was inferred.",
            "speed_check": {
                "source": "https://doi.org/10.17632/whj3wxhw8j.1",
                "finding": "On a separate gearbox, three encoder and tachometer averages differed by "
                           "at most 4.75 rpm over 10 s. All three exceeded the acquisition bandwidth "
                           "screen. This cannot establish the original motors' speed scale.",
            },
            "direct_motion": {
                "source": "https://github.com/wannesdegroote/cam-follower-dataset",
                "finding": "On 1,580 reserved cam runs with measured shaft angle, allowing "
                           "separation and guide drag reduced mean trace RMS from 4.57 to "
                           "1.93 mm at 480 Hz. Resolving events on filtered input gave 1.96 mm "
                           "at 960 Hz, with a worst run of 28.55 mm. Release counts differed in "
                           "462 runs between 480 and 960 Hz. These results do not establish "
                           "contact timing, motor speed or cable travel.",
            },
            "obtain": ["terminal voltage under load (V)", "output gearing and duty cycle",
                       "loaded speed versus torque (deg/s, N mm) or force (mm/s, N)",
                       "continuous and stall ratings at the operating temperature",
                       "synchronized shaft speed and independent load travel from startup"],
        })
    if resting:
        records.append({
            "domain": "contact", "applies_to": resting, "loose_contact": loose,
            "source": "https://doi.org/10.5281/zenodo.14959103",
            "scope": "12 contaminated steel/rubber sliding runs, nominal 24 N normal load.",
            "finding": "At 480 Hz, RMS force error relative to mean absolute measured force "
                       "reached 13.45% within runs and 39.95% across finishes.",
            "limits": "Breakaway and tipping were not measured. Resting connections without "
                      "explicit loose contact may be treated as fixed during motion.",
            "dry_sliding": {
                "source": "https://doi.org/10.17632/nbz7hs4ckn.1",
                "finding": "Dry PEEK on steel at nominal 16 N and 1 m/s. The fit overestimated "
                           "mean force in all four records of one reserved group. The largest "
                           "relative RMS error in the 480 Hz slider was 6.10%.",
            },
            "rocking": {
                "source": "https://doi.org/10.60756/uminho-jh25",
                "finding": "Across 135 limestone records (134 distinct), the opposite peak grew "
                           "in 50 measurements. Neither nominal geometry nor symmetric compliance "
                           "predicted any. With supports inferred from prior motion the 240 Hz solver "
                           "caught 37, flagged 10 false increases and incorrectly overturned 3. "
                           "Overhang release remains untested.",
            },
            "obtain": ["both materials and finishes", "lubrication and contamination",
                       "normal load (N) and slip speed (mm/s)", "static and sliding friction "
                       "coefficients (dimensionless) from separate tests", "retention method",
                       "for rocking, measured support edges, centre of mass and release angle with tolerances"],
        })
    if tree.spec.structural_cases:
        records.append({
            "domain": "structure", "applies_to": [case.id for case in tree.spec.structural_cases],
            "source": "https://doi.org/10.5281/zenodo.10829958",
            "scope": "One 1650 mm stainless hollow cantilever under cyclic bending.",
            "finding": "Using published corner geometry and elastic moduli reduced first-ramp "
                       "RMS displacement error from 0.804 to 0.129 mm.",
            "limits": "Repeated cycles on one specimen cannot isolate support motion or validate "
                      "strength, fatigue or a different assembly.",
            "history": "Force history reduced later-cycle RMS error from 0.427 to 0.129 mm "
                       "on that specimen. The static design check does not model cycling.",
            "obtain": ["as-built section, wall thickness and radii (mm)", "elastic modulus and "
                       "yield strength (MPa)", "force history (N)", "fixture translation (mm) "
                       "and rotation (rad)"],
        })
    return {
        "engineering_verification": False,
        "scope": "Reference experiments only. No design-specific defaults or uncertainty bounds.",
        "records": records,
        "inputs": input_ledger(tree),
    }


def _fallback_damping():
    from tcad.lift import _PROTOCOL

    try:
        return json.loads(_PROTOCOL.read_text(encoding="utf-8"))["controller"]["free_damping_per_s"]
    except (OSError, ValueError, KeyError, TypeError):
        return None  # Inspection also runs without the optional viewer checkout.


_COMPONENT_KEYS = {
    "design.simulation_controllers": "joint",
    "design.simulation_power.actuators": "joint",
    "design.shaft_network.spans": "shaft",
    "design.shaft_network.branches": "shaft",
    "design.shaft_network.edges": "target",
    "design.shaft_network.couplings": "joint",
    "design.shaft_network.linkages": "follower",
    "design.gear_train.branches": "shaft",
}


def _matches_catalog(part: Bought) -> bool:
    # A design can edit its copied ratings or operating conditions without changing the catalog ID.
    try:
        return load_subsystem(Path(__file__).with_name("parts") / part.catalog).spec.bought == part
    except (OSError, SchemaError, UnicodeError):
        return False


def input_ledger(tree: DesignTree) -> dict:
    """Trace numeric design inputs by stable component ID, keeping confidence qualitative."""
    from pydantic import BaseModel

    rows = {}
    nodes = tree.by_id()

    def visit(item, path, source, default=False):
        if isinstance(item, BaseModel):
            for name in type(item).model_fields:
                if name != "physical_sources":
                    visit(getattr(item, name), f"{path}.{name}", source,
                          default or name not in item.model_fields_set)
        elif isinstance(item, (list, tuple)):
            key = _COMPONENT_KEYS.get(path, "id")
            for index, child in enumerate(item):
                component = getattr(child, key, index)
                if path.endswith(".events") and hasattr(child, "at_s"):
                    component = "at_" + repr(child.at_s).replace(".", "p")
                visit(child, f"{path}.{component}", source, default)
        elif type(item) in (float, int):
            name = next(part for part in reversed(path.split(".")) if not part.isdigit())
            unit = next((u for u in ("mpa_s", "kg_m2", "j_per_c", "c_per_w", "ohm", "c",
                                    "mm_per_rad", "n_mm_s_per_rad", "n_s_per_mm", "g_cm3", "deg_s", "mm_s",
                                    "n_mm", "mm", "deg", "rpm", "mpa", "g", "n", "s", "a", "v", "w")
                         if name.endswith("_"+u)), None)
            rows[path] = dict(value=item, unit=unit, origin="schema_default" if default else source,
                              basis="assumed" if default else "declared", confidence="unverified")

    visit(tree.spec, "design", "design.yaml")
    for key, node in nodes.items():
        visit(node.spec, f"parts.{key}", node.directory.relative_to(tree.root).as_posix()+"/subsystem.yaml")
    for case in tree.spec.structural_cases:
        for name in ("loads", "material"):
            prefix = f"design.structural_cases.{case.id}.study.{name}."
            for key in rows:
                if key.startswith(prefix):
                    rows[key]["reference"] = getattr(case.study.provenance, name)
    for c in tree.spec.connections:
        joint = c.hinge or c.slide
        if (joint and not joint.drive and not getattr(joint, "bearing", None)
                and (joint.hold is None or joint.hold.strip().lower() == "free")):
            if ((joint.friction_n_mm, joint.damping_n_mm_s_per_rad) if c.hinge else
                    (joint.friction_n, joint.damping_n_s_per_mm)) == (None, None):
                rows[f"design.connections.{c.id}.fallback_damping_per_s"] = dict(
                    value=_fallback_damping(), unit="1/s", origin="protocol.controller.free_damping_per_s",
                    basis="assumed", confidence="unverified")
        if joint and joint.drive and joint.drive.part:
            prefix = f"design.connections.{c.id}.{'hinge' if c.hinge else 'slide'}.drive."
            node = nodes[joint.drive.part]
            part = node.spec.bought
            if part and _matches_catalog(part):
                drive_source = dict(origin=part.catalog, basis="specified", reference=part.datasheet,
                                    confidence="catalog_reference")
            else:
                drive_source = dict(origin=(node.directory / "subsystem.yaml").relative_to(tree.root).as_posix())
            for key in rows:
                if key.startswith(prefix) and not key.endswith(".safety_factor"):
                    rows[key].update(drive_source)
        if c.contact:
            for piece in (c.moving, c.still):
                rows.setdefault(f"parts.{piece}.surface_friction",
                                dict(value=0.5, unit="dimensionless", origin="Rapier default",
                                     basis="assumed", confidence="unverified"))
    for key, source in tree.spec.physical_sources.items():
        row = rows.get(key)
        if not row or row["basis"] == "assumed" or row["value"] != source.value:
            raise SchemaError(f"physical_sources: {key} must match an explicit numeric input and its current value")
        row.update(basis=source.basis, reference=source.reference,
                   confidence="unverified" if source.basis == "estimated" else "source_declared")
    return rows


def supply_gap(tree: DesignTree) -> str | None:
    """Controller playback can measure travel even when electrical power is unknown."""
    if not (tree.spec.simulation_controller or tree.spec.simulation_controllers):
        return None
    if tree.spec.simulation_power is None:
        return "Ideal supply only. Specify simulation_power with battery and actuator ratings for powered motion approval."
    if tree.spec.simulation_power.battery is None:
        return "Current limit only. Specify simulation_power.battery and rated voltages for powered motion approval."
    return None


def approval_gaps(tree: DesignTree, ledger: dict, requirements: list[dict]) -> list[str]:
    """Evidence obligations for nominal checks, independent of exploratory probes."""
    gaps = []
    for key, row in ledger.items():
        if row["basis"] == "estimated":
            gaps.append(f"{key} is explicitly estimated. Supply a specification or measurement.")
    if not any(row.get("scenario") and row["status"] == "pass" for row in requirements):
        return gaps
    if any(row.get("execution") == "benchmark" and row.get("status") == "pass" for row in requirements):
        gaps.append("Ideal drive benchmark only. Configure the operating inputs before motion approval.")
    if missing := supply_gap(tree):
        gaps.append(missing)
    if not tree.spec.mounted and any(row.get("status") == "pass" and
                                     (row.get("scenario") or {}).get("max_base_slip_mm") is not None
                                     for row in requirements):
        gaps.append("Base slip uses an assumed floor friction coefficient of 0.5. Verify the base and floor pair physically.")
    for key, row in ledger.items():
        if row["basis"] not in ("declared", "assumed"):
            continue
        if key.endswith(".material.density_g_cm3") or key.startswith(
                ("design.simulation_power.", "design.simulation_forces.", "design.simulation_torques.",
                 "design.simulation_floor_restitution")):
            if key.endswith(".start_s") and row["basis"] == "assumed":
                continue
            gaps.append(f"{key}: supply a physical_sources reference for motion approval.")
    for c in tree.spec.connections:
        joint = c.hinge or c.slide
        needed = []
        if c.contact:
            needed.extend(f"parts.{name}.surface_friction" for name in (c.moving, c.still))
        if joint:
            prefix = f"design.connections.{c.id}.{'hinge' if c.hinge else 'slide'}."
            if joint.drive:
                needed.extend(key for key in ledger if key.startswith(prefix+"drive.")
                              and not key.endswith(".safety_factor"))
                backlash = prefix + ("backlash_deg" if c.hinge else "backlash_mm")
                if ledger[backlash]["value"]:
                    needed.append(backlash)
            if f"design.connections.{c.id}.fallback_damping_per_s" in ledger:
                gaps.append(f"{c.id}: free motion uses fallback damping. Declare joint resistance and its source.")
            needed.extend(key for key in ledger if key.startswith((prefix+"friction_", prefix+"damping_",
                                                                  prefix+"bearing.")))
        for key in needed:
            if ledger[key]["basis"] in ("declared", "assumed"):
                gaps.append(f"{key}: supply an explicit value and physical_sources reference for motion approval.")
    return gaps
