import json

from tcad.coverage import coverage
from tcad.pipeline import Report
from tcad.schema import Connection, Design, DesignTree


def organizer(path, purpose, requirements=None):
    spec = Design.model_validate({
        "schema": "tcad/design@0", "id": "holder", "name": "Holder", "purpose": purpose,
        "budgets": {"mass_g": 55, "envelope_mm": [65, 45, 25]},
        "requirements": requirements or [], "subsystems": ["body"],
    })
    return DesignTree(spec=spec, root=path, subsystems=[])


def test_budget_pass_does_not_credit_unchecked_bores(tmp_path):
    purpose = ("Fit inside 65 x 45 x 25 mm and under 55 g. "
               "8.6 and 12.6 mm holes, 20 mm centers, 18 mm deep. Wall 25 mm.")
    report = Report("holder", budgets=[{"subject": "holder", "metric": "mass_g", "status": "pass", "value": 54}])
    result = coverage(organizer(tmp_path, purpose), report)
    assert result["advisory"]
    assert result["unmapped"] == ["8.6 and 12.6 mm", "20 mm", "18 mm", "25 mm"]
    assert [link["field"] for link in result["mapped"]] == ["envelope_mm", "mass_g"]
    assert [b["status"] for b in result["budgets"]] == ["pass"] + ["not_checked"] * 3
    assert coverage(organizer(tmp_path, None), report)["unmapped"] == []


def test_links_match_dimension_roles_and_retain_failed_and_missing_results(tmp_path):
    purpose = ("20 mm centers both ways take 8 mm shanks in front and 12 mm behind. "
               "Add 0.6 mm to each diameter. Leave at least 3 mm under each 18 mm deep hole. "
               "8.6 and 12.6 mm holes. 18 mm wide.")
    goals = [
        {"id": tag, "statement": tag + " bore", "metric": "bore_error_mm", "max": 0.05,
         "bore": {"piece": "body", "tag": tag, "center_mm": [0, y, 21], "depth_mm": 18,
                  "min_floor_mm": 3, "shank_mm": shank, "clearance_mm": 0.6}}
        for tag, y, shank in [("front", -10, 8), ("rear", 10, 12)]
    ]
    report = Report("holder", requirements=[{"id": "front", "status": "fail"}])
    result = coverage(organizer(tmp_path, purpose, goals), report)
    assert result["unmapped"] == ["20 mm", "18 mm"]
    assert [row["status"] for row in result["requirements"]] == ["fail", "not_checked"]
    assert result["mapped"][0]["checks"] == ["front"]
    assert result["mapped"][1]["checks"] == ["rear"]
    assert result["mapped"][-1]["checks"] == ["front", "rear"]
    json.dumps(result, allow_nan=False)

    trial = organizer(tmp_path, "8 mm front and 12 mm rear shanks with 0.6 mm added to diameter, below 55 g.", goals)
    trial.spec.budgets.mass_g = 54.999
    assert coverage(trial, report)["unmapped"] == []
    trial.spec.budgets.mass_g = 56
    assert coverage(trial, report)["unmapped"] == ["55 g"]

    each = "Each socket is 18 mm deep with at least 3 mm of material underneath."
    assert coverage(organizer(tmp_path, each, goals), report)["unmapped"] == []
    goals[1]["bore"]["min_floor_mm"] = 2
    assert coverage(organizer(tmp_path, each, goals), report)["unresolved_bores"] == ["3 mm"]


def test_written_limits_need_equally_strict_budgets(tmp_path):
    report = Report("holder")
    exact = "Print a block exactly 65 x 45 x 25 mm."
    minima = [{"id": axis, "statement": axis, "metric": f"envelope_{axis}_mm", "min": size}
              for axis, size in zip("xyz", (65, 45, 25))]
    assert coverage(organizer(tmp_path, exact, minima[:-1]), report)["unresolved_limits"]
    mapped = coverage(organizer(tmp_path, exact, minima), report)["mapped"]
    assert len(mapped) == 1 and {"x", "y", "z"} <= set(mapped[0]["checks"])
    for text in ("Within 50 x 45 x 25 mm", "Maximum width: 5 cm", "Under 0.04 kg",
                 "Fit inside 65 × 44 × 25 mm", "At most 65 by 45 by 24 mm"):
        result = coverage(organizer(tmp_path, text), report)
        assert result["unresolved_limits"] and result["unmapped"]
    tree = organizer(tmp_path, "Within 7 x 5 x 3 cm and below 0.06 kg.")
    assert not coverage(tree, report)["unmapped"]
    tree.spec.budgets.envelope_mm = None
    assert len(coverage(tree, report)["unresolved_limits"]) == 3


def test_projection_limits_must_cover_each_nut_group_and_assembly_height(tmp_path):
    tree = organizer(tmp_path, "Screw tips protruding 0.5 to 2.5 mm past the nuts. Maximum assembled height 24 mm.")
    report = Report("holder")
    assert len(coverage(tree, report)["unresolved_limits"]) == 2
    tree.spec.connections = [
        Connection(id=name, a="base.mount", b="plate.mount",
                   fasten={"screw": "M4", "nut": True, "min_protrusion_mm": low, "max_protrusion_mm": high})
        for name, low, high in [("left", 0.5, 2.5), ("right", None, 3)]
    ]
    tree.spec.budgets.envelope_mm = (64, 32, 24)
    gaps = coverage(tree, report)["unresolved_limits"]
    assert len(gaps) == 1 and "right" in gaps[0]
    right = tree.spec.connections[1].fasten
    right.min_protrusion_mm = 1
    assert coverage(tree, report)["unresolved_limits"]
    right.max_protrusion_mm = 2
    result = coverage(tree, report)
    assert result["unresolved_limits"] == result["unmapped"] == []
    assert result["mapped"][0]["checks"] == ["fasten:left", "fasten:right"]
    tree.spec.purpose = "Bolts protrude no more than 2.5 mm."
    assert not coverage(tree, report)["unresolved_limits"]
    tree.spec.purpose = "Maximum screw protrusion 2.5 mm. Minimum screw protrusion 0.5 mm."
    assert not coverage(tree, report)["unresolved_limits"]
    tree.spec.purpose = "Bolts protrude 0.6–2.5 mm."
    assert coverage(tree, report)["unresolved_limits"]


def test_width_phrasings_and_strict_boundary(tmp_path):
    report = Report("holder", budgets=[{"subject": "holder", "metric": "envelope_x_mm",
                                        "value": 58, "status": "pass"}])
    for text in ("Must be less than 50 mm wide", "Width ≤ 50 mm", "Width <= 50 mm",
                 "Width must not exceed 5 cm", "Width < 58 mm", "Must be at most 50 mm"):
        assert coverage(organizer(tmp_path, text), report)["unresolved_limits"], text
    goal = [{"id": "size", "metric": "envelope_x_mm", "max": 58, "statement": "width"}]
    report.requirements = [{"id": "size", "status": "pass", "value": 58}]
    assert coverage(organizer(tmp_path, "Width < 58 mm", goal), report)["unresolved_limits"]
    assert coverage(organizer(tmp_path, "Width ≤ 58 mm", goal), report)["mapped"][0]["checks"] == ["size"]


def test_slot_and_bore_dimensions_cannot_cover_each_other(tmp_path):
    goals = [
        {"id": "key", "statement": "Key", "metric": "slot_error_mm", "max": 0.01,
         "slot": {"piece": "body", "tag": "key", "center_mm": [0, 0, 21], "axis": "x",
                  "width_mm": 4, "length_mm": 16, "depth_mm": 5, "min_floor_mm": 2}},
        {"id": "pin", "statement": "Pin", "metric": "bore_error_mm", "max": 0.01,
         "bore": {"piece": "body", "tag": "pin", "center_mm": [0, 15, 21],
                  "diameter_mm": 4, "depth_mm": 18, "min_floor_mm": 3}},
    ]
    purpose = ("A slot and a hole 5 mm deep. A slot with 3 mm under the slot. "
               "A 6 mm wide slot, 16 mm long. A 4 mm wide slot, 5 mm deep.")
    result = coverage(organizer(tmp_path, purpose, goals), Report("holder"))
    assert result["unresolved_bores"] == ["5 mm", "3 mm", "6 mm"]
    assert [row["field"] for row in result["mapped"]] == ["length_mm", "width_mm", "depth_mm"]


def test_strict_mass_and_missing_pitch_direction(tmp_path):
    goals = [
        {"id": tag, "statement": tag, "metric": "bore_error_mm", "max": 0.01,
         "bore": {"piece": "body", "tag": tag, "center_mm": [0, y, 21],
                  "diameter_mm": 4, "depth_mm": 18, "min_floor_mm": 3}}
        for tag, y in [("front", -10), ("rear", 10)]
    ]
    goals.append({"id": "spacing", "statement": "Spacing", "metric": "bore_pitch_error_mm", "max": 0.01,
                  "pitch": {"piece": "body", "pitch_mm": 20, "pairs": [["front", "rear"]]}})
    tree = organizer(tmp_path, "Holes on 20 mm centers both ways. Under 55 g.", goals)
    report = Report("holder", budgets=[{"subject": "holder", "metric": "mass_g", "status": "pass", "value": 55}])
    result = coverage(tree, report)
    assert result["unresolved_bores"] == ["20 mm"]
    assert result["strict_mass_conflicts"] == ["55 g"]
    tree.spec.purpose = "Holes on 20 mm centers. At most 55 g."
    result = coverage(tree, report)
    assert result["unresolved_bores"] == result["strict_mass_conflicts"] == []
