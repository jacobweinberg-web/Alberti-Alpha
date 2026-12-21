# Workbench

[Quick answers to common questions about Alberti](QUICK_ANSWERS.md)

Start with [engine setup](#installing-the-engine) and [commands](#running-it).
See the [feature registry](FEATURES.md) for current capabilities, the [roadmap](ROADMAP.md) for priorities and the [development log](DEVELOPMENT_LOG.md)
for recent experiments and their results.

| Task                                                | Where to start                                                                                                       |
| --------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------- |
| Connect an engineering agent                        | [Tool catalog and MCP](#engineering-tools)                                                                           |
| Review original and proposed targets                | [Persistent objectives](#persistent-objectives)                                                                      |
| Find and export a passing variant                   | [Automatic design completion](#automatic-design-completion)                                                          |
| Revise part geometry from failed checks             | [Agent redesign](#agent-redesign)                                                                                    |
| Reproduce a false pass                              | [Adversarial checks](#adversarial-checks)                                                                            |
| Check socket diameter, pitch and remaining material | [Measured dimensions](#measured-dimensions)                                                                          |
| Understand a design                                 | [Design format](#what-a-design-looks-like) and [two-part bracket](examples/plate_bracket/)                           |
| Try a hinge and slide                               | [Servo lid and hand-operated drawer](examples/hinged_box/)                                                           |
| Test whether a turning head stays attached          | [Pip](examples/turning_robot/README.md) and the [torque benchmark](engine/benchmarks/README.md#turning-robot)        |
| Drive a mechanism with a gearbox                    | [Swing arm, rack and flywheel](examples/spur_pair/README.md#drive-a-mechanism)                                       |
| Size and preview a transmission                     | [Belt and pulleys, roller chain and lead screw](examples/transmissions/README.md)                                    |
| Build and reverse a gear train                      | [Spur pair, compound reduction and fixed-ring planetary drive](examples/spur_pair/README.md)                         |
| Program a simulated controller                      | [Computer box and servo pointer](examples/computer_box/README.md)                                                    |
| Diagnose a failed lift                              | [Robot arm walkthrough](examples/robot_arm/README.md) with an intentionally weak shoulder                            |
| Check the rebuilt part under load                   | [Automatic plate study](examples/automatic_plate/README.md)                                                          |
| Mesh a STEP part and inspect stress                 | [Drilled plate](examples/step_solid/README.md)                                                                       |
| Supply a 3D mesh and compare displacements          | [Solid study and JSON schema](examples/solid_block/README.md)                                                        |
| Study bending, yielding and vibration               | [Cantilever and STEP example](examples/cantilever/README.md)                                                         |
| Check simulation assumptions                        | [Physics and Lab](PHYSICS.md) and [shared viewer and lift worker](../packages/workbench-viewer/src/)                 |
| Fit an actuator curve                               | [Calibration guide](CALIBRATION.md) and [synthetic measurements](examples/actuator_calibration/synthetic_servo.json) |
| Change the engine                                   | [Python source](engine/src/) and [tests](engine/tests/)                                                              |

Keep personal designs in their own project folders. From `workbench/engine`,
`uv run tcad init ../../../my-design` creates a sibling of this checkout.
Use a fresh directory under `workbench/lab/` for each local experiment.
Git ignores that directory, so keep original measurements separately.

To bring a Meshy, Tripo or local 3D generation service into a conversation,
see [Connect a 3D generation provider](GEOMETRY.md). The optional bridge imports
unverified reference assets separately from the engineering model.

## Adversarial checks

From the source checkout, install the viewer dependencies for the Rapier cases.
Run the paired checks and replay one case with a fresh output path.

```sh
vp i --filter=@t3tools/workbench-viewer... --frozen-lockfile
uv run --project workbench/engine --frozen python -m tcad.adversarial --discover --out discovery.json
uv run --project workbench/engine --frozen python -m tcad.adversarial --seed 42 --count 36 --out audit.json
uv run --project workbench/engine --frozen python -m tcad.adversarial --seed 42 --family paired_motion --index 2 --out crossing.json
```

Each index generates a valid control and a defect. The runner checks one targeted
verdict per case. It uses the trusted organizer example in memory for bore diameter,
depth, remaining floor and fixed-axis fit. Compact fixtures exercise slide and hinge crossings between samples, paired slides,
static and moving support, mount geometry, installed fastener spacing and axial insertion. The dynamics cases
exercise slide speed and hinge holding in Rapier. Structural cases compare a
tetrahedral bar with analytical axial stress and signed displacement, then test
yield, displacement limits and loads applied directly to restraints. The default run has
36 pairs per family. Blocked insertion and a written width limit that lacks a
sufficiently strict check should trigger review (`not_checked`). Wrong hinge units,
nonzero load at no-load speed and other injected faults must fail. A rejected control, unexpected
status, false pass or execution error makes the command exit 1.

The CAD workbench workflow runs seeds 42 and 731 on relevant pull requests,
pushes to `main` and `workbench`, manual runs and nightly runs. Each seed covers
19 families with 36 pairs each. Manual and nightly runs add a fresh random seed
with `--discover`. GitHub schedules the nightly run at 04:17 UTC once the workflow
is on the default branch. Any failed pair fails the job. Download the
`cad-adversarial` artifact within 14 days.

Replay a finding with the report's `--seed`, `--family` and `--index`. Check that
the control and defect represent the intended physical distinction. After confirming
a finding, copy its entry from `regression_candidates` into
[the retained cases](engine/tests/adversarial_regressions.json). The engine tests
rerun those cases and verify the generated parameters still match. Execution
errors stay in the report for diagnosis. The workflow does not automatically promote failures.

Compare runs using the same seed, case IDs, parameters and suite hash. The engine
hash identifies the evaluator. Reports contain the actual checks and outcomes.
The detection fraction describes these generated cases only. It does not measure
full assembly performance, physical calibration or real-world reliability.

## Measured dimensions

Run `tcad build workbench/examples/tool_organizer --json` from the repository
root. The [six-socket example](examples/tool_organizer/design.yaml) keeps the
targets independent of the [modeled dimensions](examples/tool_organizer/holder/model.py).

Declare a `bore_error_mm` requirement for each flat-bottomed socket opening
along the part's local +Z axis. Specify its `piece`, unique functional `tag`,
opening `center_mm` in local XYZ, `depth_mm` and `min_floor_mm`. Give either
`diameter_mm` or a `shank_mm` and `clearance_mm` pair. Clearance adds to the
diameter once. Use `max` for the allowed CAD error in mm. It applies to the
largest of the opening center distance, absolute diameter and depth errors,
and floor shortfall. The example's 0.01 mm is a model comparison tolerance.
Choose physical allowances separately for your tools and printer.

For spacing, `bore_pitch_error_mm` takes a piece, pairs of bore tags and a
target pitch. The evaluator measures every pair in local XY and compares the
largest absolute error with `max`. Inspect the measured sizes and distances
under each requirement's `evidence`. Unsupported stepped, interrupted or
ambiguous geometry can return `not_checked`.

For radial material around a blind bore, set `min_wall_mm` inside `bore`.
The entire ring must be solid over the measured depth. Only material in the solid containing the opening counts toward a bore wall or a bore or slot floor. This is a hard minimum.
For clearance fits, specify `shank_mm`, `clearance_mm` and an optional `fit`
with symmetric diameter tolerances and permitted diametral clearance, for example
`{shaft_tolerance_mm: 0.05, bore_tolerance_mm: 0.1, min_clearance_mm: 0.45, max_clearance_mm: 0.75}`.
The measured bore diameter minus nominal shaft diameter, plus or minus the sum
of both tolerances, must lie inside those limits even when the CAD error passes.
For parallel shafts constrained to fixed axes, supply both `shaft_position_mm`
and `bore_position_mm` as maximum radial position errors in `fit`. The check
adds both errors to the measured XY offset from the requested center. It
compares the worst near and far side radial gaps to half the diametral limits.
Omit both for a self-centering shaft. The shaft dimensions are inputs. This does not measure a mating shaft or model deformation.

For a round-ended blind slot use `metric: slot_error_mm` and `max` with
`slot: {piece: holder, tag: key, center_mm: [0, 0, 21], axis: x, length_mm: 16, width_mm: 4, depth_mm: 5, min_floor_mm: 3}`.
The check uses overall length, width, mouth center, depth and floor shortfall.
It supports straight local X or Y slots with semicircular ends and flat floors opening along +Z.

### Module insertion and sliding fit

The [sliding case](examples/sliding_case/design.yaml) checks a rectangular payload
that is separate from the printed parts. Declare its final center and dimensions
in design coordinates, the side it enters from and the covers removed for access.

```yaml
requirements:
  - id: REQ-INSERT
    statement: Insert the module from above and refit the lid
    metric: insertion_overlap_mm3
    max: 0
    insertion:
      receiver: base
      size_mm: [50, 30, 12]
      center_mm: [0, 0, 8]
      entry: +z
      side_clearance_mm: 1
      headroom_mm: 1
      removed: [lid]
```

The box must fit within the receiver's bounds. The check sweeps it from outside
along one design axis, expanding both transverse dimensions on each side by
the requested clearance. Headroom extends the seated box toward the entry.
Parts listed in `removed` are checked at the final pose only. The reported value
is the largest overlap with any one part in mm³. This check assumes the covers
can be removed and refitted. It does not verify cover removal, cable routing,
tool access, angled insertion or the payload's mass. Without an insertion
requirement, a successful slide check says nothing about payload access.

For a slide, opposing parallel guide faces with zero total running clearance
fail automatically. One supporting face may touch. Set `running_clearance_mm`
on the slide to require minimum total play across opposing faces at each
sampled position. This is separate from `clearance_mm` for print gaps.
Choose a target for your process. A missing measurement leaves an explicit
target unchecked. Curved guides, wear and actual printed fit remain unverified.

For a captive lid, set `retention: { pull_axis: [0, 0, 1], max_play_mm: 0.5 }`
on its slide. The pull direction uses the stationary guide's frame and must
be perpendicular to travel. At each sampled pose the guide must catch both
straight outer edges of the lid within the stated lift. This assumes a rigid
straight pull. It does not check twisting, strength, flexible catches or
removal beyond the specified travel.

### Locking and loading a hinged case

The [pin clasp example](examples/pin_clasp/design.yaml) checks a removable
pin at zero degrees and loads a rectangular payload at 105 degrees.
Keep the removable pin out of the part models. Model both eyes and the
rear hinge. Declare the pin in a requirement like this one.

```yaml
- id: LOCK
  statement: A removable locking pin limits lid movement to one degree.
  metric: pin_lock_error_mm3
  max: 0
  pin_lock:
    joint: lid_on_box
    entry: +x
    center_mm: [0, -25, 14]
    length_mm: 22
    diameter_mm: 3
    clearance_mm: 0.4
    max_play_deg: 1
```

The centre is the seated pin midpoint in assembly coordinates. Entry names
the side it comes from. Both members of the hinge need a complete cylindrical
eye. Here the 3 mm pin needs 3.4 mm bores. The seated pin must span both
eyes. The engine checks the full path in and out against the parts and
installed hardware. It reports the pin and clearance volumes separately.
The numeric error is the larger total obstruction volume. The verdict also
requires matching bore geometry, a stop within the specified play in each
applicable direction, and a clear sampled hinge sweep with the pin removed.
An unverified locking pin claim can leave a design incomplete.

The rigid pin stays parallel to the hinge and fully inserted during the
lock check. The calculation allows radial play in both eyes. It does not
assess pin tilt, backing out, deformation, strength or hand access.

For a hinged lid, add `open_joint: lid_on_box` and `open_deg: 105` to the
`insertion` fields above. Keep all parts installed and omit `removed`.
The receiver must stay fixed. The check sweeps the payload from outside
at the specified angle and samples closure over the seated payload and
its margins. A sealed internal void fails even if its volume is sufficient.
Interference between closure samples can still be missed.

For collisions, inspect the reported world XYZ bounds at the indicated
pose. The report shows up to three of the largest intersecting regions.
Check placement first if parts already overlap at zero degrees.

### Sliding gates and motion limits

The [sliding gate](examples/sliding_gate/design.yaml) has a 16 mm outlet.
At 20 mm of travel both holes must line up and admit a 15 mm gauge.
At zero the plate must cover the entire outlet plus a 2 mm radial margin.

- Pair `put_at_mm` and `onto_at_mm` on two named planar faces to align
  points in the parts' **local** coordinates. A point may lie in a hole.
  The faces still need real supporting contact. Without these points,
  placement follows the face centres, which can shift when a hole changes.
- Use `gate_error_mm3` with `max: 0`. The gate's `center_mm` is the centre
  of the required closed material in **assembled** coordinates. The gauge
  runs along the chosen world axis through every part and installed fastener.
  Other joints stay at their built poses. Each slide member needs a full
  cylindrical wall with two circular rims at the specified open position
  and diameter. A blind socket with a floor uses `bore_error_mm` instead.
- The report gives both open hole centres, obstruction by piece and missing
  closed material over `thickness_mm`. The value is the largest volume error.
  A missing wall or displaced hole can also fail even if a smaller gauge fits.
  This checks nominal solids at two positions. It cannot establish flow,
  sealing, finger access, print tolerances or a physical end stop.

Use `envelope_x_mm` for the built pose, `operating_envelope_x_mm` for the
largest width at any one pose, and `swept_envelope_x_mm` for the total space
needed across all poses. Replace x with y or z for the other axes. Declare
a positive maximum for each motion limit. A gate with a built size limit
also needs an explicit motion limit on that axis.

Independent linear slides use exact stroke extrema. A single hinge uses
a continuous conservative bound around the rotating parts. If that bound
exceeds the limit and the measured poses do not establish a failure, the
result stays unchecked. Coupled motion and combined rotations are unsupported.

When design validation fails, the engine also checks Python syntax without
running the models. This diagnostic scan is limited to 512 directory entries,
32 Python files and 256 KiB per file.

### Connector access and remaining wall

Add one requirement per connector. The [example case](examples/sliding_case/design.yaml)
uses a rectangular plug entering the negative X face. The two dimensions
follow the remaining axes in XYZ order, here Y and Z. All positions are in
the assembled design frame.

```yaml
- id: REQ-PORT
  statement: Admit the plug through the left wall and leave material around the opening
  metric: connector_overlap_mm3
  max: 0
  connector:
    receiver: base
    entry: -x
    center_mm: [-28, 0, 8]
    opening_mm: [13, 7]
    plug_mm: [12, 6]
    clearance_mm: 0.5
    depth_mm: 2
    reach_mm: 3
    min_wall_mm: 2
```

The center lies on the exposed outer face. The engine sweeps the plug from
outside to the specified reach, adding clearance on each edge. It separately
checks that the declared opening is clear through the wall depth and that
a continuous rectangular frame of the requested width surrounds it throughout
that depth. The reported volume measures plug interference. A clear plug
can still fail the frame check. These are geometry checks only.

In payload receivers, matching rectangular rims on a flat exterior side and
an interior face can identify undeclared through-windows. These leave the
build incomplete until their dimensions and intended clearances are covered.
Detection is limited to axis-aligned rectangular side openings on the outer
bounds. Declare ports explicitly even if the engine does not detect them.

### Move a connector without changing the rest of the case

Start with a passing build. Before editing the same design, record the
requested center in millimeters. For example, to move the case opening 6 mm
along Y, run `tcad objectives workbench/examples/sliding_case --move-connector REQ-PORT --to-mm -28 6 8`.
This saves the goal without editing the model. Change `center_mm` in the
connector and move the corresponding cut in `base/model.py`. Then run
`tcad build workbench/examples/sliding_case --require-pass`.

The engine checks the new position and compares the rest of the design
after temporarily filling the specified opening in each version. This workflow
requires straight-edged planar parts and an unchanged design ID. It compares
placed part boundaries rounded to six decimal places in mm and design settings.
It cannot prove that a component functions or that two differently partitioned
solids are equivalent. The move stays pinned across rebuilds. Inspect the
saved objective with `tcad objectives <design>`. To release the restriction
for a broader redesign, explicitly review and accept the proposed objectives
with `--accept <proposal_sha256> --reason "<reason>"` and rebuild.

Older builds without model and objective fingerprints need a fresh build
before the viewer can show a current verdict. When starting another design,
copy only its sources and give it a new ID. Leave `build/`, `.history/` and
`.tcad/` with their original design.

### Resting and mount checks

Resting and mount checks require shared planar area within placement tolerance.
Each bolt position needs its own inward cylindrical wall with a closed circular rim
on the mating face. Assembly envelopes include installed fasteners. Individual
part envelopes describe the part before assembly. A blocked axial fastener path
leaves assembly order open for review. The check holds other parts in their
final poses and omits tools and other fasteners.
A partial contact patch alone cannot establish stability or load capacity.

An untagged wall at the declared center acquires a persistent face name.
For example, `tcad context workbench/examples/tool_organizer holder/face:rear_middle`
returns that wall after a diameter change. Keep the tag through revisions.
Existing authored names take precedence. Deliberate target changes still use
the [objective review](#persistent-objectives).

The JSON report's `coverage` section links recognized dimensions in the
design purpose to declared checks. Inspect both the links and the results.
Unmapped dimensions appear in the review notes. Unmatched socket dimensions
and recognized upper limits without sufficiently strict budgets or structured
requirements leave an open question, preventing a pass. For example, “within
50 x 45 x 25 mm” needs a bound at least as restrictive on each axis.
“Width ≤ 50 mm” permits equality. “Less than 50 mm wide” excludes it. Width
uses X, depth uses Y and height uses Z. The scan also recognizes mass limits
such as “under 55 g”. Equality violates a strict upper bound. This scan is
limited to selected units and English wording in the purpose. It cannot detect
an instruction omitted from the design or prove that every instance of a
repeated feature was declared. Compare the declarations with the original
request before relying on them.

## Agent redesign

Use `tcad redesign` when changing dimensions alone would compromise the
part's function. For example, keep the tray's full 120 mm width and
remove weight from inside its base. Replay the recorded proposals locally
from the repository root with no model calls.

```sh
tcad redesign workbench/examples/auto_shelf --piece tray --out tray-revisions --proposals workbench/examples/auto_shelf/channels.jsonl
```

The first build checks the original design. Every later build starts from
that original and applies one complete proposal. The first passing trial
produces an editable design and a manufacturing package. Inspect
`comparison.json` for the selected folder, checks, measurements and reasons.

For a second opinion on shape, configure an independent [visual reviewer](#reviewing-a-build-from-several-angles)
and put `--require-visual` before `--agent`. Only engineering passes go to the
reviewer. A specific visual issue goes back to the designer with the original
brief and earlier attempts. Each new proposal starts from the same original
and runs through both checks again. Uncertain or unavailable reviews stop
selection. An unresolved issue at the attempt limit leaves no package.
The designer is still limited to the supported numeric operations.
Exit 0 means a package was produced, 1 means no pass and 2 means an error.

For a live designer, omit `--proposals`. Read one JSON line from stdout per
request (`event: propose`), then write one JSON line to stdin with a proposal
matching the supplied schema, or `null` to stop. The last line has
`event: result`. Alternatively, put `--agent` last followed by a trusted
adapter command and its arguments. TCAD starts it once per request with
the JSON on stdin. It has 180 seconds to print just the proposal and exit.
The adapter chooses the AI provider. Requests include design contents,
the selected part's source, parameters and earlier results. Use an adapter
appropriate for the confidentiality of those inputs. No provider is called
by default. The default five attempts include the baseline and invalid
replies. Set `--attempts` between 2 and 16 to bound the run.

Select a locally modeled piece with a `model.py` source and no custom
collision proxies. A proposal contains a reason and up to 24 box or
vertical cylinder additions or cuts in local millimeters. Only validated
numeric features enter the model code. The original design and any adapter
still run as trusted local code. The part must remain one valid solid and
retain its local bounding box within 0.001 mm. Existing face tags and
engineering checks still apply. These constraints cannot prove practical
function or manufacturability. For the tray, check that the printer can
bridge the internal channels and test the floor under load.

## Automatic design completion

From the repository root, run this on a trusted design. Each trial executes its Python code.

```sh
tcad complete workbench/examples/auto_shelf --out tray-results
```

The tray starts at 120 mm wide. It must stay at least 96 mm wide and weigh at most
25 g as solid PLA. Open `tray-results/comparison.json` to see the measurements,
failed checks and selected trial. Open the selected folder as an editable design.
Its checked solids go directly into the [export package](#exporting-a-design)
under `package/`. The source folder stays unchanged.

For a new design, specify the engineering targets in `design.yaml`. Have the
model read numeric inputs from a root `params.json` by name, as in the
[tray source](examples/auto_shelf/tray/model.py). List permitted choices
in a separate root `search.json`. Include each initial value.

```json
{ "parameters": { "width_mm": [80, 90, 100, 110, 120] }, "max_builds": 5 }
```

The initial build counts toward the limit. TCAD tries nearby choices around
the trial with the fewest unresolved checks, breaking ties by normalized
target violations. Among passing trials it prefers the fewest steps from the
original across the sorted choice lists. A budget stop may leave a closer
solution unexplored. Limits are eight inputs, 4096 combinations and 32 builds.
Only declared choices vary. Any topology alternatives must already be defined
by the model. Include all relevant physical and manufacturing limits in the
design, since passing checks cover only the declared scope.

Use a new output directory outside the design. Exit 0 means a passing package
was produced. Exit 1 leaves the trial reports with no package. Exit 2 means
the request was refused or could not finish. Review pending objective changes
before retrying. Each trial needs self-contained inputs tracked by design history.

## Persistent objectives

The first plan for a new design or the first build records the design
purpose and criteria in `.tcad/objectives.json`. Keep that file with
the design when sharing it or moving to another machine. Existing
projects import the prior criteria from `build/state.json` on their first
build with this feature. The earliest purpose available is the current
one. An older conversation cannot be recovered from the design files.

Start a new session with `tcad objectives <design folder>`. The same
information is available in `tcad_inspect` and selection context. The
record contains the original and active targets, revision and latest
reason. Compare them with the proposed values in `changes`. Inspection
is read-only. A design without a baseline shows a null record.

Changes and removals remain open across rebuilds and prevent a passing
verdict. New criteria and the first written purpose join the active
baseline. Undo can restore old design files and outputs while the saved
objectives stay in place. Rebuild after restoring a version. Inspection
labels previous evidence as historical, even when its objectives match.

After reviewing an intentional change, use the proposal digest from the
reviewed output and provide the reason. An intervening edit to the
objectives invalidates that proposal.

```powershell
tcad objectives $folder --accept $reviewedProposalSha256 --reason "Revised clearance requested for the new enclosure"
tcad build $folder --json
```

The existing `--expect-requirements` option still adopts matching
criteria when given a reviewed replacement hash. It cannot approve a
purpose change. Never use a candidate's own hash to suppress a warning.
Keep an independent copy of the original digest for comparisons.
The record detects accidental changes, not who authorized them. If
both the record and generated history are lost, a new baseline cannot
recover the previous objectives.

## Engineering tools

Agents can discover the available calculations and submit JSON without
running design Python. From the repository root with the engine installed:

```powershell
tcad tools list
tcad tools describe tcad_solid
tcad tools call tcad_inspect --design workbench/examples/robot_arm
tcad tools call tcad_solid --input workbench/examples/solid_block/study.json
'{"kind":"subsystem"}' | tcad tools call tcad_design_schema --input -
```

The catalog includes design and subsystem schemas, design inspection,
cantilever analysis, static tetrahedral analysis, STEP meshing with static
analysis and actuator fitting. Study inputs use the same units and JSON
as the corresponding standalone commands. Supply the part with
`--step path/to/part.step` for `tcad_step_solid`. To retain full arrays
and interactive views use `tcad structures`.

A completed call exits 0 even if a prediction disagrees with a reference
or a material reaches yield. Inspect the returned comparisons, yield
screen, numerical checks and assumptions separately. Invalid calls exit
2 and report errors. The argument hash covers canonical JSON arguments
only.

### Diagnosing a saved build

Call `tcad_inspect` with `{}` and read `result.last_build`. Inspection reads
the saved report and never executes the design. `status: completed` means
the tool returned data. `engineering_verification` stays false.

- Check `inputs_match` and `verdict`. The verdict is `passed`, `failed` or
  `incomplete` only when the saved evidence matches the tracked files,
  objectives, model and verification engine. Otherwise it is null. Read
  `report_status` and, for a stale report, `stale_reason`.
- Read `failures` and `unchecked` for the affected checks, budgets and
  requirements. `open` lists unresolved questions. `not_checked` describes
  limitations that can remain even after a pass.
- Follow `next_actions`. Check `retention` for the joint, pull limit, result
  and repair guidance. A lid can slide freely and still lift out of its guide.

Saved reports remain historical. Fingerprints cannot detect arbitrary inputs
from outside the project. For a fresh verdict on a **trusted** design run
`tcad build <design> --json --require-pass` in a shell. This executes project
Python. Read the returned `verdict` and review `visual_review` separately.
The same MCP session sees the rebuilt report on its next inspection.

### Calibration evidence and sensitivity

`tcad_inspect` includes relevant [bench evidence](CALIBRATION.md#published-bench-comparisons)
before a build. The `calibration.records` entries identify the connections
or structural cases involved, what was measured and which inputs still
need design-specific evidence. A reference experiment never sets a rating.

Inspect `calibration.inputs` for numeric input paths, values, units where
known, origins and evidence status. Copy a path into `design.yaml` to
record the basis for a value. This example illustrates the syntax only.

```yaml
physical_sources:
  design.connections.shoulder.hinge.drive.torque_n_mm:
    value: 59
    basis: estimated
    reference: Approximation for the first prototype
```

Use the same units as the input. For shaft networks, copy each exact key
from the calibration input ledger. Spans and branches use the shaft name,
edges use the target shaft, couplings use the joint and rods use the follower.
For example, `design.shaft_network.spans.fan.shear_viscosity_mpa_s` stays
with the fan when spans are reordered. Power actuators and controllers use
the joint ID, as in `design.simulation_power.actuators.shoulder.stall_current_a`
and `design.simulation_controllers.shoulder.ticks`. Remap older list indices
to the intended component before rebuilding.
A missing path, an implicit default or a
changed value invalidates the entry. Use `specified` with a document and
operating conditions, or `measured` with a trace or trial identifier.
The engine checks the match and records the reference. It cannot verify
the document, the instrument or the applicability of a measurement.

An explicit estimate leaves approval open. A passing lift or hold also
needs sources for material densities, direct drive ratings, nonzero backlash,
modeled joint resistance, loose-contact friction, external loads and power
parameters. An omitted load start time means the start of the experiment.
Catalog drive ratings carry their library reference only while the local
`bought` record matches the shipped part. Supply explicit sources for custom ratings.
For a passive joint, omitting both friction and damping selects the viewer's
fallback damping. Specify resistance explicitly to replace it, including
zero only when justified. Open questions block `--require-pass` while
preserving the nominal measurements. Unreferenced geometry and material
values remain declared inputs and can still be wrong.

For a static structural case, put an optional `uncertainty` block beside
`study`. All three fractional half-widths and a reference are required.
These numbers illustrate syntax only.

```yaml
uncertainty:
  load_fraction: 0.08
  young_modulus_fraction: 0.05
  yield_strength_fraction: 0.04
  reference: Example only, replace with the applicable test or specification
```

The engine applies one common multiplier to all loads. With fixed geometry,
supports and Poisson ratio, stress scales with force and displacement scales
with force divided by Young's modulus. The reported `input_bounds` span both
mesh results and the declared extremes. A nominal pass becomes unresolved
when a bound exceeds the requirement or reaches the lower yield strength.
Strict export then stops. A nominal failure remains a failure.

These are conditional linear predictions. They do not cover model error,
independent load changes, geometry uncertainty or behavior past yield.
Omitting this block leaves the nominal screen in place with no uncertainty
claim. See [motor validation](CALIBRATION.md) and the
[tipping protocol](examples/tipping/README.md) for measured comparisons.

On a nominal pass, the build automatically checks these hypothetical changes
one at a time, each relative to the original inputs.

- For lift and hold, reduce all powered joint speeds by 10%. For loose
  contact, separately reduce both surface coefficients by 20%, including
  the default 0.5 where omitted. Each variation uses a temporary model at
  both simulation rates. The original geometry and ratings stay unchanged.
- For automatic linear structural checks, increase all applied forces by
  10%. Stress and displacement scale with force for a fixed linear system.
  Reaching yield makes that estimate inconclusive.

These are exploratory changes, not measured tolerances or worst-case
guarantees. Check `input_sensitivity` in the requirement results or build
brief. These hypothetical probes are marked `advisory_only`. A missed limit
or unresolved probe appears in `not_checked`. It cannot change the verdict,
rank redesign candidates or block strict export. A pass covers only the
declared checks. If a specific load margin matters, include it in the
declared load cases. Time-step and mesh agreement still govern numerical
acceptance independently.

### Stdio MCP

After [installing the engine](#installing-the-engine) with the `agent`
extra, start the server with `tcad tools serve --design <absolute-folder>`.
For clients that use `mcpServers`, replace the example path below with
the absolute path of the folder containing `design.yaml`.

```json
{
  "mcpServers": {
    "alberti": {
      "command": "tcad",
      "args": ["tools", "serve", "--design", "/path/to/my-design"]
    }
  }
}
```

On Windows, forward slashes such as `C:/projects/my-design` work in JSON.
Call `tcad_inspect` with `{}` to confirm the design ID. Use `tcad_visual`
with `{}` for the current visual packet, then supply a listed image name
such as `{"view":"front.png"}` to inspect it.

The startup paths determine which tools are available. Omit `--design`
to hide design tools. Add `--step` with a trusted STEP path to expose
`tcad_step_solid`. Tool arguments cannot switch projects. Restart the server
to change paths. The default server cannot edit or build a design. Leave
`--trusted-build` off for read-only access. Enabling it exposes `tcad_rocking`,
which executes the bound design's Python.

Use the same engine environment for builds and inspection. Different
Python or dependency versions can make a saved report stale. To use
the checkout's locked dependencies without a global install, run the first
command in a shell for a trusted design and configure the client to launch
the second. Replace both paths with absolute paths.

```sh
uv run --project /path/to/Alberti/workbench/engine --frozen --extra agent --extra mesh tcad build /path/to/my-design --json --require-pass
uv run --project /path/to/Alberti/workbench/engine --frozen --extra agent --extra mesh tcad tools serve --design /path/to/my-design
```

## Installing the engine

Agents in the app run the engine by name, so `tcad` has to be on the PATH.
With [uv](https://docs.astral.sh/uv/) installed, choose one command from
the repository root. The editable install keeps the engine connected to
the checkout for viewer-backed simulations.

```sh
uv tool install --editable ./workbench/engine                 # ordinary CLI
uv tool install --editable "./workbench/engine[agent,mesh]"  # CLI, stdio MCP and STEP meshing
```

Check it from another folder with `tcad --help`. Restart an already running
app so its agents see the new command. The CLI works without an MCP server.

## Running it

To work on the engine itself:

```sh
cd workbench/engine
uv sync
uv run tcad build ../examples/plate_bracket   # rebuild and run every check
uv run tcad view ../examples/plate_bracket    # 3D viewer at http://127.0.0.1:8123/
uv run tcad context ../examples/plate_bracket "bracket/face:foot"
uv run tcad plan ../examples/robot_arm         # the design in plain words: purpose, pieces, joins
uv run tcad guide                              # how an agent should plan, build and check a design
uv run tcad checklist                          # the planning and review questions, on or off
uv run tcad parts                              # the bought parts in the library
uv run tcad parts M4 bolt --json               # dimensions and connection settings
uv run tcad add ../examples/robot_arm servo/sg90   # copy a library part in as a piece
uv run tcad bench list                         # frozen reference problems for a pendulum solver
uv run tcad bench run rk4                      # score the built-in solver against them
uv run tcad bench score <submission.json>      # score any solver's trajectories, recomputed by Bench
uv run pytest
```

`tcad build` exits 0 when nothing failed and 1 when a check failed or visual review found issues. It exits 2, building
nothing, when the design files are invalid or an `--expect-*` fingerprint does not match. It
exits 3 when the build stopped on an error in the engine or in the design's code: the report is
still written, with verdict `failed` and an `engine` row saying where it stopped, so the last
build's verdict is never left in place. Its outputs go to `<design>/build/`: `model.glb`,
`entities.json`, `report.json` and `brief.json`.

### Exploring the whole design

`tcad guide` gives the active checklist and an index. Ask for `planning`,
`concepts`, `requirements`, `geometry`, `assembly`, `motion` or `review` as needed.
For example, `tcad guide geometry` has executable profile, revolve, loft and
sweep examples. `tcad guide all` prints the full reference. New design folders
point agents at these shared guides. Existing project instructions stay intact.

For a new mechanism, sketch the complete arrangement in a draft folder.
Include the parts that carry loads, the moving envelopes and the retainers.
Use the original limits and at least one measurable requirement or budget.
From the project containing that trusted draft, run
`tcad concept draft --out layout-a`. It runs the model code on a temporary
copy and writes the available views, mesh and `comparison.json` to a fresh
folder outside the design. It leaves the original build, history and objectives
untouched. A failed check still returns a nonzero exit and can leave useful
images. Change the draft and use a new output name to compare arrangements.
Choose the layout, record the plan and run the ordinary build before relying
on any checks. See the [paired design trials](engine/benchmarks/README.md)
for the separate measurements used to compare generation workflows.

### Reviewing a build from several angles

When a build produces geometry, look under `build/visual/<hash>/` for the PNGs and
`packet.json`. Use `--no-visual` to skip this step on intermediate builds. Put the original
request in an optional UTF-8 `visual-brief.txt` at the design root (up to 32 kB).
Otherwise the reviewer sees the design purpose. It receives the requirement statements
and images without the engineering verdict.

Compare the front and right outlines at equal scale in `silhouette.png`.
Mesh dimensions are approximate. Inspect the assembled views and compare
them with the brief. The packet lists pieces hidden in every assembled view
and adds a section through the first one. Use the transparent and exploded
views for context. Motion images move each of the first three joints separately.
For moving assemblies, the inspection worker uses the viewer's playback setup.
With a declared transmission drive it runs an unscored forward experiment,
keeping all coupled parts together. The packet records the inspection command,
scheduled load changes, shaft speeds, disconnections and any modeled fracture
time and cause. This experiment leaves the interactive player's controls alone.
It samples at 0.25, 0.5 and 1 second. Longer
programs and loads get additional frames halfway from 1 second to the end and
at the end. Branch schedules include up to one second after the last event.
Visual review requires all scheduled frames and supports up to 60
seconds. Resolve initial collision exclusions or missing worker dependencies
before retrying. If playback fails, the CLI can still return static views in
a separate folder. These cannot clear review. A few frames cannot establish
continuous clearance.

In the model toolbar, turn on **Materials** to see illustrative finishes for
recognized metals, plastics, rubber and woods. Turn it off to restore technical
colors. Rebuild older models to include the finish data. The assembly list
shows each declared material. The preview has no effect on physical properties.

Run `tcad visual <design>` for the packet location, hash and response schema. An MCP
reviewer can read `tcad_visual` and request each listed filename with `view`.
Use `tcad visual <design> --submit review.json` to record one review per packet.
Include every image in `inspected`. Cite a view and a follow-up measurement for each
finding. Confirm suspected defects against geometry or simulation and rebuild after repairs.
Changed evidence invalidates the review. Keep `report.json` for the engineering verdict.
Use `--require-visual` on build or export to require both a clear current review and
passing engineering checks. Pending, unavailable and uncertain reviews cannot satisfy it.

Images stay local by default. To automatically send new packets and images to a
vision-capable Chat Completions endpoint, configure the following in PowerShell from
`workbench/engine`. Set `TCAD_VISION_KEY` through your environment if required.
Choose an endpoint you trust with the design and any text in the brief.

```powershell
$env:TCAD_VISION_URL = 'http://127.0.0.1:8080/v1/chat/completions'
$env:TCAD_VISION_MODEL = 'your-vision-model'
$env:TCAD_VISION_COMMAND = ConvertTo-Json -Compress -InputObject @((Resolve-Path .venv/Scripts/python.exe).Path, '-I', '-m', 'tcad.vision_chat')
uv run tcad build ../examples/hinged_box --json
Remove-Item Env:TCAD_VISION_COMMAND
```

An alternative reviewer command takes a JSON argument array starting with an absolute
executable path. It reads the packet, hash, schema and named base64 PNGs from stdin
and writes one JSON review to stdout. Build JSON includes the result in `visual_review`.

**Safety disclaimer.** A pass covers the checks that ran under the modeled
conditions. It does not certify safety or fitness for use. The current
preview can still miss conflicts between a written brief and the structured
requirements. [Autonomous approval and predictive validation](ROADMAP.md#public-alpha-readiness)
remain open release requirements.

Read `verdict` in the JSON report for the check outcome. A failure takes precedence.
With no failures, missing checks, unanswered questions or no evidence give `incomplete`.
Only a nonempty set of passing checks with nothing open gives `passed`. The older `ok`
field and process exit code still say whether anything failed. Every report, a passing one
too, lists in `not_checked` what no check looks at for that design: strength beyond declared structural cases, wear and
heat, and what its drives leave out, such as a running torque or a motor named only in words.
The build prints these as `Not checked:` lines; they never change the verdict.

For automation, use `tcad build --require-pass` and `tcad export --require-pass`.
Both reject an incomplete verdict. Structural studies also accept `--require-pass`.
Read `solver_status` for numerical completion and `screening_verdict` for the
engineering screen. Rebuild after changes to the design or evaluator before
using saved selections or exporting.

For a redesign, save `requirements_sha256` from the initial report outside the design.
Run `tcad build <design> --json --expect-requirements <saved hash>` on each candidate.
Despite its name it covers everything the design is judged against: requirements, the
design's and each piece's budgets, `printer_bed_mm`, each piece's `risk` and `difficulty`
ratings, and each joint's `clearance_mm`, drive `safety_factor`, load mass and `working`.
Structural cases pin the tested piece, load, supports, mesh size, study material and provenance.
The hash also pins the simulation programs, sensor conditions, external forces,
application points, torques and power settings, including initial battery charge.
A value left at its default counts as that default. It leaves out what a redesign may change:
geometry, materials, parts and drives, placements, joint ranges and `hold`.
A mismatch exits 2 before rebuilding. See [persistent objectives](#persistent-objectives)
for change review and adoption.

The [robot arm](examples/robot_arm/README.md) shows a timed lift requirement. The simulated
lift runs in the viewer's headless worker over `alberti.lift/4`, and each requirement row
records the solver that answered. For a free-standing peak lift, set
`max_base_tilt_deg` in the scenario to limit the greatest tilt during the full
deadline, including motion after peak height. Without a limit the measurement
is informational. Protocol 4 requires a matching worker and engine. A lift through pieces that only rest on each other stays
open, because the simulation holds them fixed. A hinge that stops at half a turn or beyond is
refused, so its lift reads as not checked.

Keep `physics_sha256` alongside the objectives and use `--expect-physics <saved hash>`
for the same protection against evaluator drift. See [Physics and Lab](PHYSICS.md)
for the scope of these fingerprints, a reproducible pendulum comparison, Bench's
reference problems and the separation between experimental results and design verification.

### Diagnosing a controlled slide that stops early

On a [coupled slide with feedback](examples/network_mechanism/README.md#closed-loop-travel-control),
`tcad build <design> --json` and the latest inspection expose
`visual_review.travel`. It records the target, last reading, joint positions
and any contact pair and input torque at cutoff. A stopped slide can be the
symptom of a jam on a different output of the same motor. Confirm the named
pair in the failed CAD motion check. Lost feedback, slow progress without
contact and a load slipping after arrival need separate investigation.

For a confirmed obstruction on a stationary part, keep the original build.
Copy the design including its saved objectives and visual brief. Change only
the support's model source in the copy, preserving its function and updating
both the solid and its collision shapes. From the project directory run

```sh
tcad build candidate
tcad check-repair original candidate
```

This read-only comparison reproduces the original jam and runs the revised
GLB forward for four seconds. After arrival it reverses for four more seconds
without a reset. Each endpoint needs a subsequent unpowered reading by its
deadline. A slow drive can miss the window even with clear geometry.
The command checks the saved objectives, source changes, exported loads and
previously passing checks. It exits 0 for recovered travel, 1 for an unresolved
trial and 2 for unsuitable or stale inputs. It does not change the build
verdict. Independently check the support's function and minimum clearance
through the complete motion, including between sampled poses.

### Checking drive and retention changes

When the controller stops without an obstruction, inspect the `diagnosis`
and `breakaway` values in `visual_review.travel`. The estimate uses the
mounted mechanism's simulated mass, gravity, signed shaft ratios, dry
resistance and efficiency in each direction. It omits startup acceleration
and viscous losses at speed. Loose loads, engaged rotor branches, elastic
inputs and variable linkages are outside this estimate. An empty diagnosis
leaves the cause open.

| Finding               | Evidence                                                                                                | One change to compare                                                                                         |
| --------------------- | ------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------- |
| `insufficient_torque` | Even the frictionless startup demand exceeds stall.                                                     | A replacement stall rating with `--replacement-drive`.                                                        |
| `friction_limited`    | Adding joint drag takes startup demand above stall. The drive rating and resistance both need checking. | Lower one explicit dry resistance with `--friction-joint <joint>`.                                            |
| `backdrive`           | The load moved back after cutoff and gravity can overcome reverse resistance.                           | Increase one explicit passive resistance with `--friction-joint <joint>`. Check that both strokes still work. |
| `slow_progress`       | The shaft was still advancing at cutoff.                                                                | Investigate the speed, damping and startup before proposing a change.                                         |

Append the flag to `tcad check-repair original candidate`. Keep the saved
objectives in the copy. A replacement changes the drive requirement and
reports `same_requirements: false`. The original objective stays open.
A rating or friction edit tests a hypothesis. Support it with component
data or measurements before relying on it.

Read `retention` in the build JSON even if playback finishes. A hinge
constraint can keep a loose part in place on screen. For a single failed
pull check, revise only the guide or keeper source and use
`--retainer <piece>`. The same declared play limit must pass along with
the motion check. Missing evidence and unbounded screens cannot confirm
retention. Assembly order, off-axis loads and strength remain separate.

## Exporting a design

From the repository root, choose a new output directory outside the design.

```sh
tcad export workbench/examples/hinged_box --out box-package
```

Export rebuilds trusted design code and saves a version. The assembly STEP
includes placed hardware. Each solid has its own local STEP and STL in
`parts/`. Import STL in millimeters. See `bom.json` for the parts list and
`ASSEMBLY.txt` for mating references and unresolved checks. The notes do
not establish assembly order, tool access or physical fit.

Export reopens STEP and checks the intersection volume against each
original and restored solid within numerical tolerance. It also compares
the oriented STL triangles to the source tessellation at export precision.
This detects misplaced holes that preserve overall dimensions and volume.
The STL check expects the engine's own triangulation. A third-party mesh
of the same shape can use different triangles.

Before publishing, the engine verifies the complete set of parts, hardware
counts, notes and report. It records file hashes and part bounds in
`manifest.json`. Direct export in the app checks the inventory, hashes,
STEP framing and STL bounds against the new package. It requires the current
engine and a trusted design. A manifest cannot establish trust in the program
that produced it.

A failed check or a changed source prevents export. An incomplete build
produces a review package. Check the verdict in `report.json` before using
the files. A successful command means the files were written. It does
not certify the design for fabrication.

## What a design looks like

`design.yaml` lists requirements, budgets, subsystems and connections. Each subsystem directory
holds `subsystem.yaml` (interfaces, budgets, material, placement) and `model.py`, whose `build()`
returns a `tcad.Model`. Faces named with `model.tag(...)` get IDs of the form
`<subsystem>/face:<tag>` that survive regeneration; untagged faces get a `~hash` ID that does not.
A subsystem with `children` is an assembly; its children live in folders inside it.

A design says what it is for in `purpose`, and so does each piece; a piece's `material` can say
`made: print`, `buy` or `workshop` (a print material such as PLA counts as printed). The build
shows a `--` line for each of these left unsaid, and `tcad plan` prints them all in plain words.
A hinge or slide with no `drive` that gravity would move fails until it has a `hold`: `free` for
one meant to swing, or what keeps it put, such as `lock pin` (shown as `--`: nothing checks it).
While a design waits on the one answer that would change its mechanism, size or power source,
`design.yaml` holds it as `question`; `tcad validate`, `plan` and `build` write
`build/brief.json`. The model pane shows the question even before geometry exists. After a build,
expand the verdict above the model to see failed targets first, followed by checks missing evidence,
passing checks and what the build left out. A pass covers only the checks that ran. Mass appears
when the build can calculate it for the whole design, even without a mass target. The brief checks the same design files tracked by undo, including material
and geometry sources. When they or the criteria change, rebuild to see new
results. The panel also requires the server to confirm the saved version.
Keep model inputs inside the design. External files and environment variables
are outside this comparison.

Before modelling, an agent answers a checklist of planning questions (what it is, what does the
work, size and load, pieces, joins, what holds each moving piece, how each is made, what could
fail), and a reviewer works through a second list. The built-in questions are in
`engine/src/tcad/templates/checklist.json`. A person's own checklist, `~/.alberti/checklist.json`
(or under `ALBERTI_HOME`), holds only their changes: the built-in questions they switched off and
the ones they added. It applies to every design. `tcad checklist` lists the questions (`--json` for
agents); `add "<question>" [--review]`, `off <id>`, `on <id>`, `remove <id>` (your own questions
only) and `reset` change them. `tcad guide` prints the guide with the questions in force, and a
design's `AGENTS.md` sends its agent to `tcad checklist --agent`, so an edit reaches existing
designs. Switching a question off changes what the agent plans and reviews, never what the build
checks: with `risk` off, a piece with no harm rating still shows in the build. In the app the same
list is under Settings, Planning checklist: tick, untick, add, remove and reset, and a reset keeps
a dated copy of the old list beside it.

A design stands free on the floor, its lowest point, unless it says `mounted:` with how it is
held down. The `stand` check recomputes the support footprint from mesh points at floor level
for each sampled joint position, one joint at a time. It includes installed hardware and declared
loads in balance. The centre of mass must stay strictly inside the footprint and moving parts
must stay above or on the floor. Separate static assemblies must also balance
on their own feet or through compressive reactions at shared horizontal
contact patches. Unresolved moving supports need a separate check. A mounted design shows `--`. The
3D view draws the floor as a grid, and its physics lets a free design tip over.
The physics player keeps a held joint still.

Each piece can carry a `risk`: a rating from 1 to 10 of how badly someone could be hurt if it
breaks, and why. From 7 the build shows `--` (its strength is not checked); from 9 a printed piece
fails. Each printed piece also gets a `make` line from its shape: the way up that needs the least
support on a `printer_bed_mm` printer (220 x 220 x 250 by default), rated 1 (no supports) to 3 (split
it), or a failure when it fits no way up. The viewer shows both when a piece is clicked.

A piece's `difficulty` (1 to 5) says how hard it is for an agent to design. With `risk` it picks
the model that designs it, listed by `tcad plan`: the strongest for difficulty 4 or risk 7 and
up, a standard model for difficulty 3 or risk 4 to 6, a small one otherwise; a 5 is split into
`children` first. The lead settles shared dimensions, keeps coupled pieces together,
delegates independent work where useful and reviews the complete assembly.

### Finding and installing hardware

Search with `tcad parts M4`, or call the read-only MCP tool `tcad_parts` with
`{"query":"M4 bolt"}`. Use `--json` on the CLI for millimeter dimensions, sources and
the `fasten` settings for a fixed length. To let the engine choose a length, give
only the size on a bolted connection, for example
`fasten: { screw: M4, head: hex, nut: true, washers: true }`.

For a separate component use `tcad add <design> spacer/m4x5`. Other examples include
`screw/m2_5x10`, `bolt/m4x16`, `nut/m4` and `washer/m4`. The library generates
these pieces on demand. Screws and bolts have a `seat` at Z=0 and a `shank` running
down to the `tip`. Rings and nuts have a `base` at Z=0 and a `bore` along Z. All have
a `top` face. Separate pieces require placement and do not receive connection
fastening checks. Installing the same hardware both ways doubles its mass.

Socket screws, nuts, washers and generic steel spacers cover M2, M2.5, M3, M4 and M5.
Spacers use washer diameters with 2, 3, 5 or 10 mm heights. Hex bolts cover M3 through
M5 using [nominal head dimensions](https://www.ugatu.com/media/uploads/pdf/fichas-tecnicas/ISO_4017_DIN_933.pdf)
and the library's screw lengths. Confirm supplier dimensions and availability before
ordering. The shapes omit thread detail and tool clearance.

### Matching parts to a shaft

Run `tcad parts shaft/d8x100_grooved --json` or send the exact shaft ID as the
`tcad_parts` query. The `nominal_mates` list includes matching coupler ends and
placement guidance. It also appears in `tcad_inspect` and shaft selection context.
For example, the matching ring's base sits at local Z = 95.05 mm on this shaft.
A plain shaft of the same diameter has no ring recommendation.

Use subsystem `placement` to align local Z axes. A build with catalog shafts
checks each catalog bore against the rebuilt shaft surfaces. This screen requires
full bore coverage and a shaft ending at the midpoint of each rigid coupler seat.
Partial engagement fails this layout rule. Missing or ambiguous coaxial shafts
leave the seat unchecked. These checks do not create joints.

### Checking a shaft assembly

Use `tcad add <design> <catalog-id> --json` to get the actual generated IDs and
directories. Use those names in connections, including when adding duplicate parts.

Read the `shaft_assembly` checks in `tcad_inspect` after rebuilding. A seated part
can still slide, spin freely or have no clear installation path.

- `shaft_retention` reports the gaps on either side of a bearing or bushing. Total play
  assumes the nearest seated collars, rings or coupler ends remain fixed. It includes
  the gaps of neighboring free bearings in the same stack. External housings and
  holding forces require separate checks.
- `shaft_stack` evaluates worst-case axial travel. In each bearing or bushing
  `subsystem.yaml`, set `width_tolerance_mm` to the symmetric width error and
  `axial_play: { min_mm: 0, max_mm: 0.15 }` to the allowed range for the stack
  (illustrative numbers only). On each stop set `stop_face_tolerance_mm` to bound
  the installed face location along the shaft, including groove float and placement
  error. The check adds both stop errors and every intervening width error. Missing
  bounds leave the calculation open. A negative minimum indicates possible binding.
  The stop tolerance must cover ring travel in either direction inside its groove.
  Set `axial_play.max_center_offset_mm` to check the built position against equal gaps
  between immediate neighbors, even when the total travel is acceptable.
- `shaft_dependency` checks for radial screws aligned with collar and coupler holes
  and reaching the shaft. `shaft_torque` flags missing locks. A touching screw
  cannot establish preload or torque capacity. A smooth shank in a smaller tap-drill
  hole may also trigger interference because the shapes omit thread engagement.
- `shaft_sequence` tests straight insertion along shaft-local Z using conservative
  annular sweeps. It reverses a removal order and can suggest installing rings
  last. It checks radial insertion of a recognized locking screw after the collar
  is installed. Check ring expansion, coupler installation, tooling and other paths separately.

### Choosing layout components

Search by family or exact catalog ID. For example, run `tcad parts linear bearing --json`
and then `tcad add <design> linear_bearing/lm8uu`. Each generated layout component includes
an editable copy of its geometry and dimensions. Its `bought.unconfirmed` entry keeps
verification incomplete until the stated assumptions have been reviewed against the
actual part. Catalog density may be an effective value for estimating mass.

| Assembly              | Example catalog IDs                                                           | What to check                                                                                                            |
| --------------------- | ----------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------ |
| Bearings and bushings | `bearing/b6000`, `linear_bearing/lm8uu`, `bushing/d8x12x10`                   | Shaft diameter, fit and housing clearance. Bearing internals are omitted.                                                |
| Shaft retention       | `shaft/d8x100_grooved`, `retaining_ring/d8`, `collar/d8`                      | Align the ring with the groove. Neither the ring nor the collar automatically constrains motion.                         |
| Inserts and standoffs | `insert/m3`, `standoff/m3x12`                                                 | Check installation bore and usable thread depth with the supplier.                                                       |
| Compression springs   | `spring/d10x20`, `seat/d10`                                                   | The coil is rigid at free length. No spring force or compression limit is inferred.                                      |
| Motor assemblies      | `motor/square42x48`, `bracket/stepper42_35`, `coupler/rigid_5x8`              | Motor and bracket expose a `mount` pattern. The motor has no drive rating.                                               |
| T-slot frames         | `extrusion/p2020x100`, `tnut/m4_2020`                                         | Insert from the end. Check the profile against the actual extrusion series.                                              |
| Electronics           | `board/raspberry_pi_4`, `board/raspberry_pi_zero_2_w`, `board/arduino_uno_r3` | Measure mounting centers from the PCB's lower left. Verify connector and cable space. These are mechanical layouts only. |

The parts library (`engine/src/tcad/parts/<kind>/<part>/`) holds bought parts as ordinary pieces:
servos, gear motors, steppers, bearings, magnets, an Arduino Nano, batteries and a switch. Each
`subsystem.yaml` has a `bought` block with its catalog ID, datasheet link and numbers (torque,
speed, voltage, current), and lists under `unconfirmed` any size the maker's drawing does not
give; the build shows those as `--`. A density is set so each part weighs what its datasheet says.
`drive: { part: <piece> }` takes a joint's torque or force and speed from that part. A mount's
face tag may name several flat faces in one plane, such as a servo's two tabs.

A mount can carry `spline_teeth`: a servo's `output` and its horn's `hub` (both in the library).
Joining two splines with different counts fails the connection. A hinge a library servo drives
gets an `attachment` check: the servo's spline is bolted to a horn with the same teeth, the horn's
centre screw holds (`fasten` on that connection, which carries the hinge), and every piece that
moves is screwed to the horn. Each missing link is named; touching faces count for nothing. The
check fails the build but leaves the motion, clearance and torque checks to run on their own, and
the viewer shows it when the servo or a piece it moves is selected.

Connections put the pieces in place. `put: lamp` with `onto: desk` rests the lamp's lowest face on
the desk's top face, centred; either end can name a face instead (`desk/face:top`, a tag or a face
ID), and `offset_mm` and `turn_deg` slide and turn it along that face. `a` and `b` instead bolt two
`mechanical_mount` interfaces together, holes lined up. The placement rule:

- Each assembly arranges its own members, inner assemblies first, so a sub-assembly moves as one
  rigid piece. The design itself is the outermost assembly.
- A written `placement` is kept exactly, and the connection checks still judge it.
- A piece without one snaps onto an already placed piece through the first listed connection
  between them, solved in its parent's frame. When no connection reaches any unplaced piece, the
  first one left in the list stays at the origin and the rest follow from it.
- When bolt holes allow more than one turn (one hole, a symmetric pattern), the turn nearest the
  piece's own orientation wins, ties broken by angle. A connection that cannot be made fails its
  check with the reason: the piece stays at the origin when a face is missing, and sits on the face
  with its holes off when only the holes disagree.

A bolted connection can add `fasten: { screw: M3x12, nut: true }` (also `washers: true` and
`head_on: a`): one socket head cap screw per hole by default, or a hex bolt with `head: hex`, with a hex nut on the far side when asked,
plain shapes sized from ISO 4762, 4032 and 7089 (`engine/src/tcad/hardware.py`). A bare size
such as `M3` picks the shortest standard length that meets the length limits at every hole.
For example, `fasten: { screw: M4, nut: true, washers: true, min_protrusion_mm: 0.5, max_protrusion_mm: 2.5 }`
requires each tip to project 0.5 to 2.5 mm past the outer nut face. Either bound can be omitted.
Without explicit limits, the screw must reach through the nut and there is no maximum.
An explicit length stays fixed. If it misses the range, the report suggests a compatible
standard length when available. Rebuild to check seating and clearance after changing it.
Recognized protrusion limits in the design purpose need matching declarations on all nut
groups for strict export. Declare overall height separately with `envelope_z_mm`.

The `fasten` check fails when
the screw does not reach through the nut, or, with no nut, 1.5 diameters into the far piece; when a
hole it passes through is under its diameter plus 0.2 mm; or when a head, nut or washer overlaps a
piece. Heads, nuts and washers also need actual bearing contact around the screw axis.
A head that floats or passes through an oversized opening fails even if the screw is long
enough. This checks geometric seating only. Thread strength and preload remain unverified.
Fasteners are steel, hang under the `a` piece in `model.glb` (each node's `extras.hardware`
gives kind, size and connection), count in that piece's mass, and are totalled in `report.json`'s
`hardware` and the build's `Hardware:` line. They are not part of the interference and motion checks.

`report.json` records each piece's resulting `placement` and where it came from, which `tcad context`
shows. `tcad add <design> <folder>` copies a piece, or a whole design as one assembly, into a design
under a free ID; connect it afterwards.

A connection can carry one joint: a `hinge` (`range_deg`) or a `slide` (`range_mm`) that moves the
piece it places, with everything that piece carries. The built pose is position 0, so exports,
mass and envelope are unchanged. Each joint gets three checks: `motion` steps it through its range
and fails at the first position where something hits, `print_gap` fails when the smallest gap
while moving is under `clearance_mm` (0.3 mm by default), and `drive` is described below.

A joint can name its `drive` (a hinge's `torque_n_mm` and `speed_deg_s` or `speed_rpm`, a slide's
`force_n` and `speed_mm_s`, all optional) and a `load`, a mass at a point it carries. The `drive`
check bounds the torque (hinge) or force (slide) needed to hold the load against gravity
throughout travel, including combinations of up to three active axes. Mass and centre come from each piece's geometry and
density, as for the mass budget. It fails when the drive gives less than `safety_factor` (1.5 by
default) times that. Missing data cannot produce a pass.

Use `working` for the external load during motion. Supply `against`, `basis`
and `measured`. A hinge takes `torque_n_mm` with `speed_deg_s` or `speed_rpm`.
A slide takes `force_n` with `speed_mm_s`. Exclude modeled gravity, friction and
damping from this load because the engine adds them before applying the safety
factor. The check caps available effort at the linear drive curve for that speed
and the continuous rating. It flags impossible loads even when other evidence
is missing. A pass requires a measured load, a known operating point, known
resistance and a continuous rating. The current catalog supplies continuous
ratings for torque only. A full-turn driven hinge with no `working` shows `--`. The
build then prints `Works:` and `Still open:` lines, and its verdict is never "all checks passed"
while one is open. `tcad plan` explains each drive: motor, built-in gearbox (`gearbox_ratio`),
what it turns and how directly, and what it must do. `model.glb` and `report.json`
list the joints for the viewer, each with its `speed`, `drive` name, `needs` and `effort` (what the
drive gives, or null). Each piece's node in `model.glb` carries the `mass_g` and
`center_of_mass_mm` (in its own frame) the checks use, fasteners hung under it included.
The [CAD inertia tensor](PHYSICS.md#cad-inertia) describes how that mass
is distributed about the center. Rebuild older designs for lift verification.

### Running a mechanism

Play starts from the displayed pose. A motor rating supplies no command. Unlocked
joints can move under gravity, contact and external loads. Bind one modeled computer
to a rated position joint using `simulation_controller` in
[the computer box example](examples/computer_box/design.yaml). The logical connection
uses ideal feedback at 60 Hz and holds the final target. Other ordinary drives stay
passive. Standalone transmission previews wait for a manual direction command.

To push a movable piece, add this top-level entry in `design.yaml` and rebuild.

```yaml
simulation_forces:
  - { piece: pointer, force_n: [0, 0.01, 0], start_s: 0.3, duration_s: 0.15 }
```

For an off-center push, add `point_mm: [20, 0, 24]` to the force entry. Give this
point in assembled design coordinates at rest. It follows the piece during motion.
Omitting it applies the load at the piece's center of mass. Choose a point on the
actual part. The solver accepts arbitrary coordinates without testing surface contact.

A pure torque uses the right-hand rule in N mm. Both torque and force directions
stay in world axes (Z up).

The lift stability check credits positive net work from external loads.
It estimates work from force and torque, including the moment of an
off-center push, and the velocities at both ends of each integration step.

```yaml
simulation_torques:
  - { piece: pointer, torque_n_mm: [0, 0, -0.2], start_s: 0.4, duration_s: 0.2 }
```

Overlapping loads add. Up to 64 intervals of each kind may run within the first hour.
Use a movable link or a loose payload. A fixed base cannot receive a playback
load. The separate standalone transmission solver accepts no body forces.
For a lift or hold trial with external forces or torques, explicitly set
`allow_external_loads: true` in the requirement's `scenario`. This scores the
externally loaded experiment only. Without that permission the result is unchecked.
Changing support, inputs or an attached payload's location requires objective review.
Trial payloads also retain their starting placement and contact mode.
Controller-only and current-limited trials can report travel. Powered motion
approval requires battery and actuator ratings with supporting evidence.

When a design includes simulation inputs, lift and hold requirements run the
configured mechanism at 240 and 480 Hz. The requirement row has
`execution: configured`. Its `benchmark` field shows a separate ideal drive
sweep for comparison. Only the configured result decides that requirement.
A controller holds its last target after its tick budget. A pass covers only
the tested time window and declared metrics. Transmission lifts remain unsupported.

Without simulation inputs the row has `execution: benchmark`. A passing ideal
sweep leaves motion approval open until the operating inputs are configured.
A mismatch between the design and embedded inputs leaves the trial unchecked.

For coordinated motion, replace `simulation_controller` with `simulation_controllers`,
a list of up to 64 programs. Several may share a box. Each controls a different
joint. A state can sense another unlocked joint, including a passive one.

```yaml
simulation_controllers:
  - box: computer
    version: 1
    joint: pointer_turn
    ticks: 180
    states:
      - { target: 75, when: at_least, value: 65, next: 1 }
      - { target: 10, when: at_most, value: 15, next: 0 }
  - box: computer
    version: 1
    joint: flag_turn
    ticks: 180
    states:
      - {
          target: 0,
          when: at_least,
          value: 40,
          next: 1,
          sensor: { joint: pointer_turn, measurement: position },
        }
      - {
          target: 65,
          when: at_most,
          value: -30,
          next: 0,
          sensor: { joint: pointer_turn, measurement: velocity },
        }
```

This example requires two modeled position drives. The second waits for the
first to reach 40 degrees, then returns when the first reverses at 30 degrees
per second or faster. Hinge readings use degrees and degrees per second.
Slide readings use mm and mm per second. Without a sensor, a threshold reads
the controlled joint's position. Timers use `after_ticks` without a sensor.
Sensors are ideal. Each controller reads the same completed physics step at
60 Hz. The next step applies the new commands. Each program holds its last
target when its tick budget expires.

#### Contact and limit switches

Use these states inside a controller to wait for contact and then return near the
upper stop. The example assumes a 0 to 90 degree joint and three modeled pieces.

```yaml
states:
  - target: 0
    when: at_least
    value: 1
    next: 1
    sensor: { measurement: contact, piece: weight, other: computer }
  - target: 90
    when: at_least
    value: 1
    next: 2
    sensor: { measurement: limit, joint: pointer_turn, side: high, margin: 5 }
  - { target: 10, when: after_ticks, value: 180, next: 2 }
```

A contact switch reads 1 if the two pieces exchanged a positive normal impulse
during any physics step in the current control tick. This includes a fast
slide stopped by the fixed-frame sweep between samples. The reading clears
on the next tick unless another impulse occurs. A loose test weight needs
`contact: true` on its placement connection. Mere geometric proximity, rigidly
joined pieces and contacts excluded by the solver cannot trigger the switch.
A limit switch reads position at the tick boundary. It closes within the stated
margin of the low or high end, including overtravel. Position conditions and
limit switches use the same solver precision. A trace keeps the raw value,
so a closed switch may show a position just short of the threshold due to
rounding. Use degrees for hinges or mm for slides. For either switch, test
`at_least` 1 for closed or `at_most` 0
for open. The model omits wiring, switch bounce and hysteresis.

#### Shared actuator current

To simulate a current ceiling, give every controlled joint an idle and stall
current at the operating voltage. The numbers below are synthetic test inputs.

```yaml
simulation_power:
  max_current_a: 0.105
  actuators:
    - { joint: pointer_turn, idle_current_a: 0.05, stall_current_a: 1.0 }
    - { joint: flag_turn, idle_current_a: 0.05, stall_current_a: 1.0 }
```

For each actuator the estimate is idle current plus the difference between
stall and idle current multiplied by the absolute fraction of rated effort
requested after the mechanical drive limits. At every substep, the supply
reserves idle current and scales all actuator efforts proportionally to fit
the remaining budget. If idle demand exactly meets the ceiling, the motors
draw idle current with no budget for additional effort. Reordering the
actuator ratings leaves the allocation unchanged. If idle demand alone exceeds the ceiling, the model
cuts all actuator power and reports `overload`. Feedback logic keeps running.
Omit `simulation_power` to leave current unestimated and effort unconstrained
by supply. The estimate does not verify electrical safety.

The trace's optional `power` object gives each actuator's requested and
allocated amps, shared `supply_a`, `limited` and `overload` at the final
substep of each tick. `peak_requested_supply_a` tracks the highest combined
request across all substeps since startup. A commanded actuator blocked
against a fixed surface or a stop on its own parent uses a conservative
stall-current bound. The parent can be freestanding. Inspect
`jam_current_bound` for the current step and `jam_current_bound_seen` for
earlier steps. This estimate cannot establish actual winding current.
The same settings affect configured lift and hold trials.

#### Battery and motor temperature

These optional inputs extend `simulation_power`. The numbers illustrate the
format and have no measured hardware basis. Use the battery block only when
every controlled actuator has a rated voltage. Add thermal data independently
to each actuator for which you know the parameters.

```yaml
simulation_power:
  max_current_a: 1.5
  battery:
    full_voltage_v: 6
    empty_voltage_v: 4
    internal_resistance_ohm: 0.2
    capacity_ah: 1
    initial_soc: 0.9
    cutoff_v: 4.2
  actuators:
    - joint: pointer_turn
      rated_voltage_v: 6
      idle_current_a: 0.05
      stall_current_a: 1
      thermal:
        ambient_c: 20
        initial_c: 20
        winding_resistance_ohm: 4
        thermal_capacity_j_per_c: 8
        thermal_resistance_c_per_w: 15
        shutdown_c: 80
```

State of charge starts at `initial_soc` (0 to 1). Each substep subtracts
delivered amp-seconds divided by `3600 * capacity_ah`. Open-circuit voltage
interpolates linearly between the two voltage endpoints. The solver finds
the terminal voltage consistent with that voltage minus shared current
times internal resistance. Both stall effort and unloaded speed scale with
terminal voltage up to their rated values. Empty charge or voltage at or
below cutoff disconnects the actuator supply until playback restarts.
Read `power.battery` for charge, pre-load and terminal voltages and the
cutoff reason. A disconnected output reads zero volts.

The single-temperature motor model uses allocated current as a winding
current estimate. It integrates copper heating (`I^2 R`) and cooling to ambient
with a time constant equal to thermal resistance times heat capacity.
Reaching `shutdown_c` disables that actuator on the next substep. It cools
and stays off until restart. Read `power.thermal` for temperature, loss
and shutdown. Unpowered parts remain subject to gravity, momentum and
contact. The simulated controller keeps running through supply loss.

The model omits controller consumption, PWM conversion, regeneration,
temperature-dependent resistance and measured battery discharge curves.
Use the traces to investigate failure modes. Check actual current,
temperature and operating limits separately.

Run `vp exec node packages/workbench-viewer/src/computer.ts <design>/build/model.glb`
from the repository root to trace the embedded programs. A separate program JSON
file as the last argument overrides them for that run. The trace includes measured
position, target and feedback with units. Physical wiring and sensor errors
remain outside this model.

Each program's `trace` ends at its own tick limit. A shorter program holds
its last target until the longest program finishes. With `simulation_power`,
each result includes a `power_summary` covering this entire shared run.
`through_tick` gives the last tick sampled and `final` gives the actuator's
power reading at that tick. `first_shutdown_tick` is the first 60 Hz sample
showing thermal shutdown, including during the hold. It is null when no
shutdown was observed or the actuator has no thermal model.

See [joint resistance](PHYSICS.md#joint-resistance)
for optional friction and damping coefficients and how to measure them.
Set [drive backlash](PHYSICS.md#drive-backlash) to model lost motion when
a drive reverses effort.
Use [loose payloads](PHYSICS.md#loose-payloads) to simulate a piece that can
slide off its support.

For a geared drive, start with the [spur pair](examples/spur_pair/design.yaml),
[compound train](examples/compound_train/design.yaml) or
[planetary train](examples/planetary_train/design.yaml). Build the example,
open **Simulate** and try **Play** and **Reverse**. The
[gear walkthrough](examples/spur_pair/README.md) explains the difference
between a specified operating point and a loaded motor preview, and how to
supply evidence for a tooth bending check. The examples leave loaded tooth
contact unverified.

To see one motor drive two loads, build [shared power](examples/shared_power/README.md).
Press **Play** in **Simulate** and watch the handwheel jam, disconnect and
reconnect. Compare each rotor's speed with the shaft directly beneath it.
See [shared mechanical power](PHYSICS.md#shared-mechanical-power) for the
load, clutch and energy assumptions.

For a motor with more than one transmission path, build the
[four-shaft power split](examples/shaft_network/README.md). It combines
an external gear pair, a belt and a chain. The inspector shows the speed of
each shaft and the mechanical power at both ends of each connection.
See [shaft networks](PHYSICS.md#shaft-networks) to adapt the layout.

To drive moving parts, build the [shared lift and crank](examples/network_mechanism/README.md).
In **Simulate**, press **Play** to raise the load. The crank turns three
times before the slide reaches 24 mm and stops the motor. Press **Reverse**
to lower it. See [coupled mechanisms](PHYSICS.md#coupled-mechanisms) to
bind hinges and slides to shafts.

For reciprocating motion, try the [geared slider crank](examples/slider_crank/README.md).
The piston moves 28 mm out and back while a rigid connecting rod pivots
on two pins. The same [planar linkage](PHYSICS.md#planar-linkages) can
drive a rocking arm in place of the piston.

For a shaft network, **Simulate** shows the input reaction when a stop
holds the drive. A confirmed cycle obstruction can stop every connected
shaft. Use **Reverse** to back away. Add [motor ratings](PHYSICS.md#shaft-motor-heating-and-stops)
to see estimated current, winding loss and temperature. A thermal trip
keeps the motor off until the simulation is reset.

Add an [elastic input shaft](PHYSICS.md#elastic-input-shaft) to see
windup, transmitted torque and shear stress. A simulated overload can
disconnect the motor while the downstream assembly coasts or stays
blocked. The inspector retains the readings at break until reset.
Use [flexible branches](PHYSICS.md#flexible-branches-and-resonance)
to compare peak stress, reproduce a cascading failure and see which
shafts lose power when a neighboring shaft breaks.
Add [shaft damping and fatigue](PHYSICS.md#shaft-damping-and-fatigue)
to track dissipated energy and damage from repeated stress reversals.

### Joint simulation limits

- Joint simulation supports hinges and slides, one per connection. For a
  closed loop use a mounted shaft network with an explicit planar linkage.
  The build checks [coordinated interference](PHYSICS.md#coordinated-cycle-collision)
  over the common shaft cycle. Look for `cycle_collision` and, on failure,
  the parts and driven input angle under `gears.cycle.collision` in `build/report.json`.
  Print clearance, pin fit, loaded gear contact and load capacity remain unchecked.
- For ordinary joints, the build checks individual and paired poses.
  Individual clearance checks keep other joints at 0. Collision checks also combine
  pairs of joints at endpoints and quarter intervals, skipping poses already covered
  by the individual sweeps. For two slides, the engine also finds the region of travel
  where the bounding boxes overlap and tests the solids at a representative pose.
  These checks can miss contacts between probes or with three joints moving together.
- Individual sweeps check 21 evenly spaced positions and 0. Collision checks also
  probe the closest approach of each pair of bounding box centers. Off-center
  features can still pass through each other between probes.
- Where moving pieces touch the still ones, the gap is not measured; the check says to print them
  separately. It cannot tell a face sliding flat on another from a pin with no clearance.
- The drive check is for holding still only. It leaves out friction, the effort to speed up and
  slow down, and anything pushing on the piece; the safety factor is the only allowance for them.
  Gravity is 9.81 m/s2 down the design's Z axis.

`tcad build` runs each design's `model.py` files in a separate Python process that gets no
credentials from the environment and returns only geometry data, so design code cannot change
the verdict on its own build. It is still ordinary Python with the user's permissions, able to
read and write files and use the network, so only build designs you trust.
