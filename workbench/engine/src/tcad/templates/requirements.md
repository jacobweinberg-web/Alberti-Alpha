# Requirements and engineering checks

On a new conversation or handoff, read `tcad objectives <design folder>` or the objectives in `tcad_inspect`.
Keep the saved purpose and limits through redesigns. If proposed changes differ, identify them before editing.
Only adopt a revised objective when the person has requested that change. Never use a candidate's own hash to
silence a change warning. Keep the original target available for comparison.

For engineering calculations run `tcad tools list`, then `tcad tools describe NAME` for its JSON inputs.
Use `tcad tools call NAME --input study.json` with a design or STEP binding when listed.
Check the returned evidence and limitations before summarizing the result. Keep inferred inputs distinct from measurements.

When a part has a defined static load, support conditions, material properties and a stress or displacement limit,
declare a structural case for that piece in design.yaml and reference it from the requirement.
Use `tcad tools describe tcad_step_solid` for the study fields. Use the piece's own axes.
State uncertain inputs as assumptions and leave unknown conditions open. Never weaken the objective to get a pass.

Convert requested dimensions into independent targets in design.yaml before modeling.
Use budgets for overall limits. For overall X, Y and Z sizes use separate requirements
with `metric: envelope_x_mm`, `envelope_y_mm` or `envelope_z_mm` and numeric `min` and/or
`max` in mm. There is no nested `envelope` or `dimension` field. A bounding box
cannot establish circularity or an internal diameter.

For a through-hole, never use the blind socket check below. Keep its required diameter
and passage in the requirements. If no check applies, retain a numeric target such as
`{id: REQ-PASSAGE, statement: Through clearance of at least 6 mm, metric: through_clearance_mm, min: 6}`.
This metric is uncomputed and the build will mark it unchecked. Inspect the solid
separately and report that limit. Do not remove the requirement to get a pass.

For a straight blind socket opening upward in the piece's
own coordinates, use one requirement per hole, with a unique functional tag that stays
the same through revisions. For example, an 8 mm shank plus 0.6 mm extra on the diameter
means an 8.6 mm bore. The example tolerance is for comparing CAD geometry, not print fit.

```yaml
budgets: { mass_g: 54.999, envelope_mm: [65, 45, 25] } # below 55 g, within 65 x 45 x 25 mm
requirements:
  - id: REQ-SOCKET
    statement: Fit the front left tool.
    metric: bore_error_mm
    max: 0.01
    bore:
      {
        piece: holder,
        tag: front_left,
        center_mm: [-20, -10, 21],
        shank_mm: 8,
        clearance_mm: 0.6,
        depth_mm: 18,
        min_floor_mm: 3,
      }
```

Use the opening center, including Z. For a specified diameter use `diameter_mm` instead
of the shank and clearance pair. For center spacing, add a `bore_pitch_error_mm`
requirement with a maximum error and `pitch: {piece: holder, pitch_mm: 20, pairs: [[front_left, front_middle]]}`
using declared bore tags. Model the geometry separately. Never derive targets from the
finished shape. Read `coverage.unmapped` in the build report and compare the checked
requirements against the original request. The purpose scan can miss conditions.
Report any unchecked dimensions explicitly, even if the declared checks pass.

For a minimum radial wall around a bore, add `min_wall_mm` inside `bore`. When shaft
and bore diameter tolerances and permitted clearance are known, add a nested
`fit: {shaft_tolerance_mm: 0.05, bore_tolerance_mm: 0.1, min_clearance_mm: 0.45, max_clearance_mm: 0.75}`.
These are example symmetric tolerances and diametral limits. Never assume them for a build.
For a blind round-ended slot use `metric: slot_error_mm`, a maximum CAD error and
`slot: {piece: holder, tag: key, center_mm: [0, 0, 21], axis: x, length_mm: 16, width_mm: 4, depth_mm: 5, min_floor_mm: 3}`.
Length is end to end. Only local X or Y and a flat bottom opening along +Z are supported.
