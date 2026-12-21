# Alberti Physics and Lab

See [published bench comparisons](CALIBRATION.md#published-bench-comparisons)
for measured beam deflection, [sliding force](examples/tipping/REPEATS.md)
and [free rocking after impact](examples/tipping/ROCKING.md).

The [contact calibration tool](examples/tipping/contact/README.md) fits
sliding friction, peak resistance and edge compression from measured
trials. It checks force errors on separate runs. Transferring those fits
to a particular rocking body still requires matching contact measurements.

For actuator measurements, start with [actuator calibration](CALIBRATION.md).
It fits linear drive v1 and scores separate held-out traces. The included
servo data is synthetic. The [geared motor trials](examples/actuator_calibration/README.md)
use published measurements. The [load sweep](examples/pulley_lift/README.md#load-coverage-and-low-speed-errors)
tests the same solver at two rates and flags an unresolved encoder frequency
discrepancy. The [startup model](examples/pulley_lift/README.md#startup-and-load-pickup)
separates drum winding from payload motion. The [speed check](examples/actuator_calibration/SPEED.md)
compares synchronous pulse streams. Neither changes the drive defaults.
The [cam experiment](examples/actuator_calibration/CAM.md#continuous-contact-and-free-flight)
checks follower travel given recorded shaft angles and separates contact
timing errors from sensitivity to encoder filtering. The [support study](examples/tipping/ROCKING.md#estimating-supports-from-earlier-motion)
and [compliant foundation](examples/tipping/compliance/README.md) test
different explanations for rocking errors. Only the support study runs
the shared Rapier solver alongside its analytical model.
For a rigid CAD assembly the [geometry experiment](examples/tipping/GEOMETRY.md)
predicts a swing from floor edges and material-weighted mass properties.
[Declared variations](examples/tipping/VARIATION.md) bound the prediction
and flag ambiguous outcomes. These experiments leave build verdicts unchanged.
The pendulum experiment below has its own validation and no actuator data.
Its source fingerprint includes the CLI. Replay older pendulum archives
with their original checkout.

## Scope of motion checks

The configured trial runs the design's controllers, external loads and power
settings. An ideal drive sweep remains available for comparison. The two
experiments can disagree even when each converges at both step rates.
See [running a mechanism](README.md#running-a-mechanism).

The viewer and inspection worker reject initial collision exclusions. A starting
pose below the floor is invalid. A mounted prismatic guide can carry a nested
slide's static reaction along an axis perpendicular to the guide. More general
moving-parent reactions remain approximate. The stall-current estimate
includes a stop attached to the joint's parent even when the assembly can
recoil, as well as fixed surfaces. When the parent moves, a separate fixed
surface must supply enough opposing impulse along the joint to arrest its
relative momentum. This keeps a slight base tilt from turning floor support
into a stall during travel. For a stop on slides back to that same parent,
the solver sums remaining travel projected along the contact normal in
the yielding direction. Once this falls within the contact allowance an
opposing impulse can signal a jam. A separate moving body can still yield.
The estimate is for electrical
screening and adds no mechanical force at the stop.

A locked joint keeps its selected pose relative to its carrier. The carried
pieces share a rigid body, but each piece retains its own transform for
collision geometry, force application points and display. A lock under a
moving joint follows that joint. A lock on the base follows the base.

Each `advance` call accepts a finite interval from zero to 60 seconds.
Fractional ticks carry over to the next call. Larger or invalid intervals
raise an error before advancing. For scheduled loads, `substeps_per_tick`
reports the regular subdivision.
The solver splits a substep when a nonzero force or torque starts or ends.
It applies the full load over that interval. For forces on a slider with a
fixed-frame sweep stop or on its descendants, work uses the displacement
of the point where the force acts. When a hinge on a fixed frame is corrected
at its limit, work for that step uses the point's displacement for a force
or the hinge's angular displacement for a torque. This includes travel before
an impact even if both endpoint speeds are zero. An impact detected from
travel outside the endpoint velocity bounds also uses this rule. For a
single assisting torque, the solver reconciles work over the approach
with the measured angle at impact. Other loads use endpoint power.
The solver accumulates positive net work and estimates the positive portion
of a power reversal by linear interpolation between samples away from impacts.
For a directly loaded, independent passive joint on a fixed frame, it also
estimates when dry friction brings the joint to rest. This prediction assumes
constant effort until the stop. Contacts and changing loads can shift it.

For an externally loaded passive hinge on a fixed frame without friction
or damping, a constant-moment estimate splits the step near impact. A
seated stop balances the outward moment. When correcting overtravel, a
direct coaxial child hinge keeps its absolute orientation and spin unless
its own travel limit intervenes. This correction does not resolve a general
multi-body impact with several simultaneous contacts.
These extra steps leave the controller and measurement clocks unchanged.

## Structural studies

Solid studies check the geometric term omitted by linear strain. The maximum
principal magnitude of the omitted quadratic term must stay within 1% of the
peak absolute linear principal strain. This numerical screening policy applies
to both automatic meshes, declared uncertainty and load probes. It does not
establish a material limit or physical accuracy. Outside that range the
screen is unchecked even if equilibrium and yield checks look favorable.

Use [automatic structural cases](examples/automatic_plate/README.md) to
check fresh geometry on every build. A case is evaluated once at each
of two mesh sizes even when several requirements reference it. Lift
checks continue to use the assembled mechanism and two time resolutions.

To start from a single STEP solid, see the [automatic meshing and stress viewer example](examples/step_solid/README.md).

For a supplied volume mesh, use the [3D solid study](examples/solid_block/README.md). It checks force and moment balance and compares optional displacement references separately.

Run [a rectangular cantilever study](examples/cantilever/README.md) for
static stress, elastic displacement, three unloaded bending modes and
bilinear yielding. This separate study does not feed compliance back
into rigid-body motion.

## Accuracy sweep

The [experiment runner](../packages/workbench-viewer/src/accuracy.ts) uses
the installed viewer dependencies. Run from the repository root in PowerShell.
Each output path must be new. The local lab directory is ignored by Git.

```powershell
New-Item -ItemType Directory -Force workbench/lab | Out-Null
$runner = "packages/workbench-viewer/src/accuracy.ts"
vp exec node $runner workbench/lab/run01.json
vp exec node $runner workbench/lab/run02.json - workbench/lab/run01.json
```

For the actual motor-driven arm, first [build the five candidates](examples/robot_arm/README.md).
Use the stronger candidate's GLB as the second argument instead of the dash.
For example, with `$output` set to the directory printed by the comparison:

```powershell
$arm = Join-Path $output "stronger/build/model.glb"
vp exec node $runner workbench/lab/arm01.json $arm
vp exec node $runner workbench/lab/arm02.json $arm workbench/lab/arm01.json
```

Each experiment runs at 120, 240, 480 and 960 Hz with 4, 8 and 16 solver
iterations. The archive records settings, source hashes, versions, the
optional GLB hash and measurements for each combination. Scalar quantities
use SI units. Arm traces give rise in mm, starting one tick after release.
The arm variants isolate base mounting and explicit zero elbow resistance
one at a time. The hold trial uses its own drive schedule.

- TCAD experiments include free fall, a sliding carriage, simple and
  compound pendulum periods, double pendulum energy drift, a balanced
  arm, two driven links, backlash take-up and a loose payload. The ideal
  4:1 reducer uses output ratings derived from a motor. There is no
  simulated tooth contact or shaft compliance.
- The `rapier_` cases use the backend directly to isolate momentum and
  energy in head-on collisions and oblique impacts, spring dynamics,
  a frictionless incline and rolling. The 10 micrometre rolling variant
  changes only the contact tolerance for that experiment.
- A metric marked `converged` has full-grid spread within its absolute
  tolerance and, where an independent reference exists, every error
  within that tolerance. This is an empirical check over a finite grid.
  A null reference tests consistency alone. Missing or nonfinite readings
  are unstable. Inspect `errors` for experiments that could not run.
- Exit 0 means all metrics cleared the grid. Exit 1 flags uncertainty.
  Exit 2 indicates missing or unstable results. An incompatible archive
  or invalid input raises an error. Baseline comparison records metrics
  that lost converged status, requiring matching benchmark sources,
  model hash, references and tolerances. It does not certify hardware.

Normal lift checks run two independent trials at 240 and 480 Hz. Inspect
`measurement` and `refinement` in the requirement row. If a decision
changes, the result becomes `not_checked`. A hold still fails when both
runs violate a common limit, even if another criterion is uncertain.
`criteria_agree` describes the decisions only. It is weaker than passing
the full experiment grid. For an unmounted powered hinge carrying another
joint the worker also repeats each trial at four and sixteen constraint
passes. These extra runs check only peak rise or minimum held rise.
`height_sensitivity` records the range of all the height measurements.
A spread above 1 mm or a probe below the target blocks a pass. A failure
at both rates stays a failure. Each requirement in the report names its
evidence method. The tolerance flag describes only the measured height or
mesh change. None of these computations establishes physical validation.

## Diagnose a sweep

From the repository root, give the diagnostic runner an existing sweep
and a new output path. The optional third argument accepts the JSON result
from the [arm trial comparison](examples/robot_arm/HARDWARE.md) for that
exact archive and GLB. Preserve the raw trial separately. Matching hashes
link the inputs but cannot authenticate a measurement.

```powershell
$diagnose = "packages/workbench-viewer/src/diagnostics.ts"
vp exec node $diagnose workbench/lab/arm01.json workbench/lab/diagnosis01.json
```

Read `investigations` first. Each metric's ratio is the larger of grid
spread and maximum absolute reference error, divided by its own tolerance.
The mean gives each supplied metric equal weight. Any ratio above one
requires review regardless of the mean. Missing references contribute
spread only. A stable result can still be physically wrong.

In `ranked`, the worst signed residual is simulation minus reference.
Rate sensitivity holds iterations fixed, and iteration sensitivity holds
rate fixed. Each span is the largest such range. The controls compare
existing experiment variants. A smaller spread after mounting can guide
a base-contact investigation but cannot establish the correct mounting.
Arm peaks are also sampled on common 120 Hz ticks to isolate sampling effects.

Exit 1 means a flagged metric or a trial outside its uncertainty bounds,
including synthetic trials. Exit 2 means invalid data or a command error.
The runner recomputes the supplied grids and rejects incomplete grids.
It cannot detect a whole experiment omitted from the archive. Exit 0 applies
only to supplied evidence. No verdict certifies a design or changes solver settings.

## Run controlled rework experiments

From the repository root, pass the accuracy sweep and a fresh output path.
Supply the original GLB for sweeps that used one. The runner recomputes
diagnostics, selects experiments for flagged metrics and checks archived
control values exactly before writing a report.

```powershell
$rework = "packages/workbench-viewer/src/rework.ts"
vp exec node $rework workbench/lab/arm01.json workbench/lab/rework01.json $arm
```

- Rolling tests cross 100, 10 and 0 micrometres of contact allowance
  with the original step and the smallest integral subdivision faster
  than 960 Hz. The raw 100 mm radius sphere records peak slip on every
  step as well as final slip, travel, velocity and spin. A setting that
  works on this plane may destabilize other contacts.
- Arm tests cross free and fixed mounting with default and zero passive
  elbow resistance. Each trial runs a half-second cycle and a separate
  half-second lift with a one-second hold. The lab measures minimum cup
  rise during the hold and maximum base tilt over the full hold scenario.
  Peak-only lifts also record maximum free-base tilt, its step and final tilt.
  A declared `max_base_tilt_deg` applies throughout the trial at both step rates.
  The production hold verifier still requires a free base. Mounting changes
  the physical problem. A fixed base cannot validate a freestanding design.

Read `isolated` for pairs differing by one factor and `ranking` for
comparisons against the original. An improvement must lower the worst
tolerance ratio without a new failing metric or a matched peak or hold
height loss over 1 mm. Among improvements, fewer remaining flags rank
first, then greater worst-ratio reduction. Check `improved` even for the
first entry. Arm ratios measure variability only. Inspect absolute heights
and tilt in `candidates` before deciding whether the arm works. The
`armHeight` comparison applies the example's 40 mm lift and hold thresholds.
It lists unchecked criteria and mounting changes. A lower spread can
coexist with a failed hold.

Exit 0 means the experiments completed. Review `untested` for flags with
no experiment. Exit 2 means the run failed. The runner changes no design
or solver defaults and grants no engineering verification.

## Try a controlled experiment

From `workbench/engine` run the following commands. Use a fresh output directory each time.

```sh
uv run tcad physics inspect
uv run tcad physics compare ../examples/pendulum.json --out ../lab/pendulum-01
uv run tcad physics replay ../lab/pendulum-01
```

All three operations return JSON. The same commands after `uv run python -m alberti_physics`
work without loading the CAD or harness modules. An agent can call them in a project
terminal, read the compact summary and embed the returned absolute plot path as a Markdown
image in chat. The archive holds every sample. A comparison exits 0 for numerical
agreement, 1 for a tolerance violation and 2 for invalid requests or replay errors.
A failed numerical check still produces an archive. No outcome authorizes an engineering pass.

Change `replacement` in a copy of the JSON and compare again. Linear damping takes a
coefficient in inverse seconds. Quadratic damping takes inverse radians. The two
coefficients have different dimensions and should be chosen for a stated hypothesis.
Both runs share everything except damping. Select `split` in the baseline to run both
with a different integrator. Keep a new directory for each experiment. No rebuild is needed.

```python
from alberti_physics import Damping, Simulation

original = Simulation()
branch = original.fork(Damping(model="quadratic", coefficient=0.8, unit="1/rad"))
test = branch.run()
restored = original.run()
```

Forking constructs a validated frozen value. Restoring means using the unchanged
original again. For persisted runs, `experiment.json` contains both configurations,
the hypothesis, inspection metadata, sample columns, differences, validation and
integration timings. Random seed is null because the model uses no randomness.
Keep the returned `evidence_sha256` separately and pass it to `replay --expect-sha256`.
Replay requires the matching implementation and runtime, reruns both branches,
and checks the deterministic evidence and rendered SVG. Elapsed time is excluded
from the evidence digest. It is an observation, not reproducible simulation state.
Archives store equations and source fingerprints. Retain the matching source and
environment separately. Replay never executes archive content.

## Ownership and audit

| Boundary                        | Owner and contract                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                        |
| ------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Design                          | Python `tcad` owns design YAML, build123d/OpenCascade geometry, static checks, objectives and verdicts. Generated GLB geometry is in design millimetres with Z up, masses in grams and joint travel in degrees or millimetres.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                            |
| Interactive and headless motion | TypeScript `workbench-viewer` owns the Rapier world, force limits, contacts, drive controller and fixed-step integration at the rate in `src/protocol.json`. It converts to metres, kilograms, radians and seconds. Rendering applies a display transform. The headless worker reads the original design frame. Preview centers wide finite hinges around mid-travel to keep both solver limits inside half a turn. Scored lift and position controllers still require finite stops strictly within half a turn of rest.                                                                                                                                                                                                  |
| Verification                    | Python `tcad.lift` speaks `alberti.lift/4`: one JSON request on the worker's stdin names the model by path and sha256, its units (mm, g, deg, s), frame (design, Z up), sampling and scenario. The worker refuses anything else and echoes what it ran with its solver identity and settings. Step rate, step cap, gravity and minimum sweep live once in the viewer's `src/protocol.json`. Python treats a mismatched echo or a measurement beyond the model's physical reach as not checked, and records protocol, step rate, steps run, model hash and solver from the answer. Static engine checks keep their own gravity so they run without the viewer. Interactive frame time never supplies verification samples. |
| State                           | Viewer state is transient. A fresh headless world starts from rest. Design history can prune versions and replace builds. Lab archives live separately and never feed `report.json`, `brief.json` or the design history index.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                            |
| Harness                         | Provider instructions use the existing project shell and `tcad`. CLI operations are model-independent. Existing chat image rendering can display the static overlay. There is no new RPC, MCP tool, dedicated panel or provider-specific implementation.                                                                                                                                                                                                                                                                                                                                                                                                                                                                  |
| Scientific simulation           | The sibling Python package `alberti_physics` owns its planar pendulum, SI parameters, measurements, Lab's validation references and plot. It does not solve the arm or override Rapier. The viewer tests pendulum periods against separate analytical references.                                                                                                                                                                                                                                                                                                                                                                                                                                                         |
| Reference evaluation            | `alberti_bench` owns the frozen reference problems, their tolerances, its reference solutions and the scorer. It imports nothing from `alberti_physics`; only `tcad bench run` calls the built-in solver to make a submission. Candidates submit data, never code.                                                                                                                                                                                                                                                                                                                                                                                                                                                        |

## Numerical contract

The pendulum has a fixed pivot, massless rod and point mass. Positive angle is signed
rotation away from downward vertical. With angle x, angular speed v, length L and
gravity g, the acceleration is `-(g/L)x - c v` or `-(g/L)x - c |v| v`. Damping is
normalized by inertia. The initial equivalent amplitude must be at most 0.2 rad.
Energy in joules is `m L² (v² + g x²/L) / 2`. This is the **linearized** potential.
The measured error is relative to that approximation. It excludes errors from
approximating sine, uncertain parameters and unmodeled effects.

The immutable registry describes each damping law. The solver resolves numeric
coefficients and the integration method before looping, advances scalar state and
stores parallel time, angle, velocity and energy columns. Classical RK4 and
symmetric splitting share this contract. The latter alternates exact half steps
of drag with exact harmonic motion. No per-step plugin lookup or callback is needed.

Linear drag and zero drag have closed-form references including the critical
limit. For positive quadratic drag a separate third-order Kutta reference
uses `max(16, ceil(256 sqrt(g/L) / hz))` substeps per sample. This bounds
the harmonic phase increment by 1/256 rad to limit artificial decay over
long traces. The nonlinear reference retains discretization error. Checks
include absolute angle and velocity errors, finite samples, consistent energy,
undamped energy conservation or bounded upward energy steps under damping.
The tolerances live in the validator and appear in every comparison. There is
no fitted or hidden physical dataset in this experiment.

## Bench

Bench grades a pendulum solver against frozen reference problems that the candidate
cannot write to. A candidate submits data only: a JSON file of the trajectories each
problem asks for. Bench never runs candidate code. It recomputes every reference and
every error itself and imports nothing from `alberti_physics` to do so.

```sh
uv run tcad bench list                     # problems, limits, reference kinds and bench_sha256
uv run tcad bench problem quadratic        # what to submit for one problem, as JSON
uv run tcad bench run rk4 --out rk4.json   # the built-in solver, through the same submission door
uv run tcad bench score rk4.json --expect-bench <saved hash> --json
```

The problems in `engine/src/alberti_bench/problems/` follow the numerical contract
above: undamped motion with conserved energy, underdamped and critically damped
linear drag against closed forms, quadratic drag against a fifth-order Dormand-Prince
integration at 32 steps per sample, and two pendulums with the same g/L whose angles
must agree to rounding. The underdamped problem is asked on three grids. Its scorecard
reports the observed order of accuracy and fails when the error grows as the step
halves. Each problem states its reference, that reference's own error bound and how
the bound was found, and its tolerances with units. Every tolerance exceeds its bound.

A submission carries `"protocol": "alberti.bench/1"`, an optional `candidate` label and
its runs. Bench refuses with exit 2 and no scorecard: unknown fields such as a score or
verdict, non-finite numbers, a grid other than the one asked (`time_s[i]` must equal
`i / hz` exactly), missing or extra columns, a run submitted twice and files over 4 MB.

A scorecard lists each problem's largest errors against its limits, `verdict`,
`bench_sha256`, `submission_sha256`, `"status": "experimental"`,
`"engineering_verification": false` and `"held_out": []`. The candidate label is
reported as self-declared. A failure takes precedence. A problem missing from the
submission is `not_checked` and makes the card `incomplete`. The command exits 0 when
the card passed, 1 when it failed or is incomplete, 2 for refused input or a pin
mismatch and 3 for an error in Bench itself. A scorecard says how closely a submission
matched Bench's references. It says nothing about a physical pendulum or a design.

`bench_sha256` covers the problem files, Bench's reference and scoring code, and the
Python and pydantic versions, computed the way `physics_sha256` is. A changed problem,
reference or tolerance changes it. Keep it from a trusted run and pass it to
`--expect-bench`. A mismatch exits 2 before scoring. Bench lives in the editable engine
package, so an agent with the user's authority can still edit it. The pin detects that
change and does not prevent it.

Bench does not yet hold held-out data or physical measurements, run candidate code, or
cover anything but the linearized pendulum. Lab's validator keeps its own references,
so a Lab comparison and a Bench score are separate checks.

## Integrity and extension policy

Lab accepts bounded JSON (16 KiB, at most 12,000 steps per branch) and fixed
model IDs. It rejects unknown fields, code paths and inconsistent damping units.
There is no arbitrary expression evaluator, Python plugin loader or user-supplied
validation function. These input limits do not constitute an OS sandbox.

The CAD builder runs a build's design Python, every piece's `model.py` and
copied library parts alike, in one child process of the engine's interpreter,
started isolated (`-I`) in the design folder with a minimal environment that
carries no tokens or credentials. Its standard input carries one line, the
engine's go with the list of sources, and then ends; what it prints goes to the
engine's standard error. `tcad build` starts the child before loading the
engine, so both load the geometry kernel at once, but the engine sends the go
only after it has loaded every module it judges the build with and read the
files below. A child whose input ends without a go, because the engine stopped
or exited first, runs no design code, and an engine that stops first stops the
child. It returns data only: each part as binary BREP, and its face records and
lost tags as JSON, which the engine checks strictly and never executes. The engine stops the child and its process tree
after `SOURCE_TIMEOUT_S` in `pipeline.py` and reads at most 64 MiB of results.
A timeout, crash, early exit or malformed result fails the rebuild rows, so the
build fails. The design YAML, `build/state.json` and the source fingerprints are
read before design code starts, so design code cannot change the verdict on its
own build by patching the engine or rewriting those files.

That child is not a sandbox. It has the OS user's authority: it can read and
write the user's files, including the engine's source and the next build's
inputs, use the network and any amount of memory, and leave processes running
after a build that does not time out. CPU is bounded only by the wall-clock
limit. The engine parses the returned BREP with OpenCascade, which is not
hardened against crafted files. A crash of the engine itself, there or in a
check, leaves the previous report in place. Full-access agents have the OS
user's authority, including the ability to edit source files.

Engineering reports record a separate `physics_manifest` and `physics_sha256`
for selected engine sources, package versions and, when required, the viewer
worker, core simulation sources, `protocol.json` and selected runtime assets. Use both
`--expect-physics` and `--expect-requirements` from a trusted reference.
A mismatch stops a pinned build before geometry execution. Unpinned evaluator
drift leaves a review question open across builds. Lab changes do not enter
this manifest. The manifest hashes files when the build starts and the worker
reads them later. Node and Rapier versions and the model's hash are known only
to the worker, so each lift row records them from its answer and `physics_sha256`
does not cover them. Local hashes and the worker's echo detect drift. They cannot
authenticate a modified verifier or cover the entire runtime, design scripts or host environment.

### Alpha drive model

The viewer and lift worker share the pure SI calculation in
`packages/workbench-viewer/src/drive.ts`. Linear drive v1 treats the design's
effort as stall force or torque and speed as unloaded output speed. For signed
speed v along the requested push, the effort limit is
`stall × clamp(1 − v / noLoadSpeed, 0, 1)`. The controller may ask for less.
The sweep duration limits the controller target only. Missing ratings permit a
constant-limit preview but prevent lift verification.

The default limit uses a backward Euler estimate of end-of-step speed from
gravity and the carried mass or moment of inertia. For a single link on a movable parent,
the estimate includes recoil of both bodies and rotation of the parent.
Coupled drives keep their chain response estimate. The battery power check
also tests the speed that free recoil could produce before contact impulses.
When a slide pushes a floor-supported base down, the estimate suppresses
downward translation while retaining rotation and lateral recoil. Support
is inferred from initial contact and then from the previous step's impulses.
Rapier integrates equal and opposite forces or torques. Constraint reactions
and simultaneous loads can change the actual response within a step. A rough
linear envelope cannot reproduce every servo, stepper or transmission. No
measured curve, supply sag, backlash or heating is implied. For a new law,
compare isolated loaded joints to analytical results and measured traces before
changing the verifier. Update the worker version and Python acceptance check
together. The evaluator manifest includes the law. Designs cannot choose a
different law for verification.

### CAD inertia

Each solid piece exports a symmetric 3 × 3 inertia tensor in `inertia_g_mm2`.
The origin is the combined center of mass, with axes in the piece's local
frame. The engine integrates the CAD volume and adds each modeled fastener
in its installed pose, including the parallel-axis shift. Each component
has uniform density. Internal mechanisms, infill patterns and unmodeled
hardware can change the real mass distribution.

The viewer and lift worker rotate the principal axes into the design frame
and convert the moments to kg m². When several pieces move as one body,
the solver combines their tensors about the shared center of mass before
creating the body's mass properties. Moving a part along the rotation axis
leaves its inertia about that axis unchanged. Moving it sideways adds its
mass times the square of its perpendicular distance to the axis.
Collision hulls still approximate contact.
For example, boring a hole through a rotor changes its axial inertia even
when the outer collision hull stays the same. Older models without tensors
retain the hull estimate in preview. Rebuild them before verifying a lift.

Preview preserves positive masses below 10 mg when the solver can represent
the mass and its inverse. Invalid declared masses stop playback. Missing mass
uses a solid PLA estimate from the mesh, with a 1 g placeholder for zero
volume. The scored lift worker still requires an explicit mass of at least
10 mg for each piece and a CAD tensor.

### Shared mechanical power

The [two-wheel example](examples/shared_power/design.yaml) uses a standalone
`compound` train with one linear motor. Set `backlash_mm` and the single
`drive.load_n_mm` to zero. Give `branches` one rotor on `driven` and one on
`output`. Each `piece` must be a separate solid with local +Z along the shaft
and its centre of mass on the axis. The build extracts each axial inertia
from CAD. It checks the initial stall margin only. Scheduled changes remain
unchecked in the build report.

Each rotor has a nonnegative resisting `load_n_mm`, an initially closed
clutch (`engaged: true`) and an optional lock (`jammed: false` by default).
Schedule changes to any of these fields in `events` at strictly increasing
`at_s` values in simulation seconds, up to 64 events per rotor over one hour.
The clock starts with the shaft command. Reverse changes the motor command
without resetting the clock. Opening a clutch frees the wheel to coast
against its own load while its gear stays meshed. An engaged lock arrests
the whole train. Simultaneous changes take effect together.

For signed speed ratio r, a wheel contributes inertia I r² and resisting
torque L |r| in input coordinates. All gears contribute their reflected
inertia once, even with both clutches open. In the direction of motion, let
a be the derivative of input speed magnitude. Each attached wheel needs
D = I r² a + L |r|. The motor supplies the gear inertia times a plus the
sum of D/η for consuming wheels and η D for returning wheels. Efficiency
η applies once per wheel path. With no lock, starting from rest requires
the reflected loads to total less than η times stall torque.

Playback integrates each constant-load interval analytically, splitting at
speed zero, changes in power direction and scheduled events. A clutch closes
by conserving angular momentum reflected to the input, preserving wheel
angle and dissipating relative kinetic energy. A lock absorbs the arrested
group's kinetic energy. In joules, signed motor work from rest equals final
kinetic energy plus load work, transmission loss, clutch loss and lock loss.
The inspector's power loss is instantaneous transmission loss in watts.
Static torque sharing is indeterminate. The preview apportions stall torque
by resisting load or equally among engaged locks when present.

This constrained rotational model assumes a fixed frame, perfectly rigid
gears and instantaneous clutches. It excludes other joints, external force
inputs, slip limits, torsional compliance and loaded tooth contact. Verify
shaft retention, mounting, clutch capacity, impact loads and strength separately.

### Shaft networks

Use [shaft_network](examples/shaft_network/design.yaml) for a tree of 2–64
parallel vertical shafts on a fixed frame. Choose one `input` shaft. Every
other shaft must have one incoming edge and a path from the input. Any
shaft may feed multiple outputs. Cycles in the shaft graph, multiple motors, separate
joint or force inputs and mixing this with `gear_train` or `transmission`
are unsupported.

- Set `drive.load_n_mm` to zero. Set motor stall torque and no-load speed as
  in the two-wheel model. Here `drive.efficiency` applies **per connection**.
- Each shaft has an ID, a reference point `center_mm` on its axis and a
  list of rigid `pieces`. Place the wheels in the CAD assembly. The XY
  coordinates define the axis and the wheel geometry determines its axial plane.
- Each edge connects `source` to `target` and names the `driver` and
  `driven` pieces on those shafts. A gear edge needs `module_mm` and the
  two tooth counts. A chain needs `pitch_mm` and tooth counts. A belt
  uses pitch diameters in mm. A belt or chain can also name a separate
  `path_piece` solid for visualization.
- Give at least one shaft a load or [moving joint](#coupled-mechanisms).
  For rotor loads use the same `branches` and event format
  as [shared mechanical power](#shared-mechanical-power). Each shaft
  accepts one detachable load rotor, including intermediate shafts and
  the motor shaft. Opening a clutch isolates that rotor only. All rigid
  wheels and downstream shafts stay connected.

For rigid connections the signed speed ratio from the driven input is the product of the edge ratios.
External gears reverse direction. Open belts and chains preserve it. At
startup each engaged load contributes its torque times the absolute speed
ratio divided by the product of the efficiencies on its path. The static
check requires a positive torque margin beyond floating-point roundoff
and no engaged lock.

During motion the solver works from leaves toward the motor. In input
coordinates, each shaft adds its own inertia times acceleration, its
attached rotor demand and the demands from its children. Only that
sum crosses its incoming edge. Positive demand is divided by the edge
efficiency. Negative demand is multiplied by it. This lets a decelerating
wheel supply a neighboring load locally. The rigid drive splits the interval
when the net power on any edge changes sign. The inspector reports watts
at both ends, positive toward the target and negative toward the source.
Their difference is the power dissipated on that connection.

The build checks axes, wheel planes, pitch geometry and initial motor
sizing. Playback treats every declared rigid connection as ideal and
uses CAD inertia for the rotating pieces. The moving chain and belt
marker illustrate mean travel along smooth paths. Path solids do not
contribute moving mass. Shaft fastening, loaded engagement, slip, slack,
backlash, elastic twist, strength and the scheduled response remain
outside the build verdict.

### Elastic input shaft

To model windup, add `input_shaft` alongside `drive` under `shaft_network`.
Omit it to retain a rigid motor connection. These illustrative values
work with the [four-shaft example](examples/shaft_network/design.yaml).

```yaml
input_shaft:
  length_mm: 25
  outer_diameter_mm: 3
  inner_diameter_mm: 0
  shear_modulus_mpa: 1000
  failure_shear_mpa: 5.35
  motor_inertia_kg_m2: 0.00002
```

The motor rotor and the driven input now have separate speeds. Enter
only the extra rotor inertia upstream of the flexible span. Every CAD
wheel and branch inertia already belongs to the driven side. A jam
can stop the wheels while the motor keeps turning and twisting the
shaft. Reverse first changes motor torque. The shaft can still push
in the original direction until it unwinds.

The model uses a uniform circular span with polar moment
`Jp = π (D⁴ − d⁴) / 32` in mm⁴. Use zero bore for a solid shaft.
Twist is motor angle minus driven angle in radians. Stiffness
`K = G Jp / L` gives torque `T = K × twist` in N mm. Surface shear
stress is `|T| D / (2 Jp)` in MPa. The example reaches its declared
limit at about 28.36 N mm and 5.11° of twist. The scheduled jam at
2 s can break it even though the initial load is below that limit.

At the first detected threshold crossing, torque transfer stops for
the remainder of that run. The rotor and driven pieces retain their
velocities unless separately stopped. The model assigns the remaining
spring energy to fracture loss. The inspector retains the twist,
stress and stored energy at break. Reset to start with an intact shaft.
Only the driven side determines the CAD collision angles.

Playback couples the rotor and spring through their midpoint velocities.
On a directly coupled output, free motion uses the same midpoint for the
load impulse and shaft work. Unilateral stops, contact and speed reversals
can require a one-sided step. At rest, an isolated brake or jam can carry
torque while delivering zero power. When several constraints can share the
reaction, the inspector may leave individual branch torque unresolved.
It refines near a potential overload peak, uses at least 1,920 substeps
per second and limits the unloaded torsional mode to 0.05 radians of
phase per step. A build that would require more than 245,760 substeps
per second refuses playback. Rapid contacts and near-threshold peaks
remain sensitive to time resolution.

The build reports the declared properties under `gears.input_shaft`.
For standalone constant branch loads it flags breakaway demand at or
above the declared limit. A lower starting load cannot rule out dynamic
failure. The dimensions and shear limit are user inputs. This model
does not verify the CAD cross section or account for keyway stress
concentrations, plastic yielding or distributed shaft inertia.

### Flexible branches and resonance

For a standalone network, add `spans` under `shaft_network` to let any
non-input shaft twist. You can combine these with an elastic input shaft.
An omitted span stays rigid. To reproduce a cascade, copy the
[four-shaft example](examples/shaft_network/design.yaml), leave its drive,
branches and events unchanged, and add this list alongside `shafts`.
All six physical inputs per span are synthetic.

```yaml
spans:
  - shaft: fan
    length_mm: 50
    outer_diameter_mm: 3
    inner_diameter_mm: 0
    shear_modulus_mpa: 1000
    failure_shear_mpa: 2.3
    hub_inertia_kg_m2: 0.000002
  - shaft: layshaft
    length_mm: 50
    outer_diameter_mm: 3
    inner_diameter_mm: 0
    shear_modulus_mpa: 1000
    failure_shear_mpa: 8.6
    hub_inertia_kg_m2: 0.000002
  - shaft: drum
    length_mm: 50
    outer_diameter_mm: 3
    inner_diameter_mm: 0
    shear_modulus_mpa: 1000
    failure_shear_mpa: 20
    hub_inertia_kg_m2: 0.000002
```

Run forward for six simulated seconds. The drum jams at 2 s. Its clutch
opens at 3 s, releasing the wound transmission. In this example the fan
shaft breaks near 3.012 s and the layshaft near 3.021 s. The drum shaft
is intact and isolated. As a control, raise only the fan shear limit to
20 MPa and run again. All three spans should survive. Watch peak stress
and the latched break times, since both failures can occur in one frame.

Each span sits between the incoming driven wheel and the rest of the
shaft. The wheel remains meshed with its driver. Its CAD inertia stays
on the upstream side. All other pieces on that axis, outgoing drivers
and the branch clutch sit downstream. Use a separate piece for each
outgoing driver that would otherwise be the incoming wheel.
`hub_inertia_kg_m2` is extra inertia permanently attached downstream.
Exclude all modeled wheels and detachable loads from it. The span is a
lumped spring. Its dimensions do not create geometry or verify a CAD fit.

Every rigid group has its own speed. For signed ratio r, group angles
expressed at input speed give local twist r × (upstream angle − downstream
angle). The solver couples all intact springs at the same midpoint,
including torque returned by coasting branches. It splits steps at stops,
clutch events and overloads. A fracture removes only that spring and
charges its remaining elastic energy to fracture loss. An isolated group
can still coast, oscillate, or break another shaft. Static lock readings
share the residual torque equally among locks in the same group, referred
to input coordinates. They cannot identify actual load sharing at rest.

Repeated reversals or periodic branch loads can amplify a torsional mode.
Compare peak stress over equal durations with different forcing periods.
For two equal springs K and three equal inertias J in a symmetric fork at
unit ratio, the in-phase load mode has undamped angular frequency
√(3K/J) rad/s. Peak amplitude depends on the drive curve, losses, and
excitation duration. Material damping and fatigue are optional per shaft.
Near-threshold events remain sensitive to integration resolution.

Shaft groups with independent angles have no prescribed common cycle.
The build leaves coordinated clearance unchecked. Joint couplings,
linkages and single-angle obstruction stops are unsupported with spans.
The inspector reports simulated overloads separately from the build verdict.

### Shaft damping and fatigue

Add either or both of these optional properties inside `input_shaft` or
an individual `spans` entry. These **synthetic** values deliberately
produce a short test. Use a fatigue reference below the shaft's declared
shear limit. Omitting either property disables that effect.

```yaml
shear_viscosity_mpa_s: 2
fatigue:
  reference_amplitude_mpa: 4
  reference_cycles: 20
  exponent: 3
```

The Kelvin–Voigt model adds viscous torque in parallel with the spring.
For shear viscosity η in MPa s, the damping coefficient is
`C = η Jp / L` in N mm s/rad. With signed twist x and relative angular
speed v, total torque is `K x + C v`. A sudden stop can cause overload
even before twist changes. Damping removes mechanical energy at
`C v² / 1000` watts. The inspector shows accumulated loss in joules.
This energy does not enter the motor winding temperature calculation.
The reported failure twist for the elastic spring assumes zero twist rate.

Fatigue uses signed surface shear from the total torque. The online
[rainflow count](https://www.mathworks.com/help/signal/ref/rainflow.html)
tracks reversals, pairs nested cycles and includes the remaining open
ranges as half cycles. A static hold can retain damage from the initial
ramp and ring-down. Time at constant stress adds none. To suppress
roundoff near equilibrium, a reversal must exceed 10⁻¹¹ of peak shear.
One motor turn or command may produce several stress cycles or none.

For each cycle, amplitude A is half its stress range in MPa.
The [Palmgren–Miner sum](https://doc.comsol.com/6.3/doc/com.comsol.help.fatigue/FatigueModuleUsersGuide.pdf#page=95)
uses a power-law stress-life curve. Each full cycle contributes
`(A / reference_amplitude_mpa)^exponent / reference_cycles`. A half
cycle contributes half that amount. Both the exponent and reference
life must be at least one. A damage sum of one breaks the shaft, as
does exceeding or reaching its instantaneous shear limit. The inspector
identifies the cause and freezes its readings. Reverse preserves damage.
Reset starts an undamaged run.

The inputs must describe the intended material and operating conditions.
This estimate assumes no mean-stress correction, endurance cutoff,
temperature dependence, progressive stiffness degradation or crack
growth. Damage percentage is a utilization estimate. It does not give
the remaining service life or establish a safe load.

### Shaft motor heating and stops

Add a `motor` alongside `drive` inside `shaft_network` to estimate
current, winding loss and temperature in playback. The following
values are illustrative test inputs. Replace them with ratings for
the actual motor, supply and cooling conditions.

```yaml
motor:
  idle_current_a: 0.1
  stall_current_a: 2
  thermal:
    ambient_c: 20
    initial_c: 20
    winding_resistance_ohm: 1
    thermal_capacity_j_per_c: 0.2
    thermal_resistance_c_per_w: 10
    shutdown_c: 30
```

One motor powers the complete network. Current varies linearly from
idle to stall with absolute motor torque at the assumed rated voltage.
At a powered hard stop, shaft power is zero while winding loss reaches
`I_stall² R`. At constant loss the temperature approaches
`ambient + loss × thermal_resistance` exponentially, with time constant
`thermal_capacity × thermal_resistance`. The solver updates the heat
balance at intervals of at most 1/1920 s while powered. Reaching the
threshold latches the drive off. Cooling, coasting and gravity can
continue. Reverse cannot reset a trip. Start a new simulation to reset
to the specified initial temperature.

The simulation inspector shows winding loss separately from transmission
loss. Without motor ratings there is no temperature estimate or thermal
cutoff. Supply sag, regeneration, changing winding resistance and
controller protection are outside this model. The build verdict does
not establish a safe operating temperature.

When a stop holds, **Reaction at input** is the signed aggregate holding
torque referred to the driven input, in N mm. Positive torque acts toward
increasing input angle. Static virtual work includes the transmitted torque
and gravity multiplied by each output's travel per input radian. The
range allows for dry friction and resisting branch loads in either
direction. A one-sided stop can only push back into the allowed travel.
This ideal static estimate excludes impact impulse and does not resolve
individual tooth, pin or bearing forces.

### Coupled mechanisms

On a mounted assembly, add `couplings` under `shaft_network` to drive
independent hinges and slides together. In the [lift and crank](examples/network_mechanism/README.md)
the elevator shaft turns clockwise as the motor turns counterclockwise.
One negative screw revolution raises the slide 8 mm.

```yaml
couplings:
  - shaft: elevator
    joint: lift
    travel_mm_per_rad: -1.2732395447351628
  - shaft: crank
    joint: crank_turn
```

Use signed millimetres per **local shaft radian** for a slide. Omit travel
for a hinge, which must share the shaft axis and can point along +Z or −Z.
Assign each moving joint once, with a separate moving group for each.
Start at zero and use free joints with optional dry friction and damping.
Fix attached weights to the moving group. Use a contact connection for a
loose payload on the group so it can leave the surface. Do not place it
directly on a shaft, rotor or belt. Rotor branches are optional here and
their clutch, jam and load settings must be constant. Nested joints,
backlash, independent drives, bearing models, point loads, additional
commands and scheduled forces are unsupported.

Playback uses one motor coordinate. For joint travel per motor radian
`k`, inertia reflects as `I k²` (or `m k²` for a slide) and signed
effort as `k F`. Each physics substep solves implicitly for the shared
speed with gravity, motor speed dependence, resistance and the direction
of power through each edge. Rapier then advances the bodies. Measured
contact impulses replace predicted support loads before synchronizing
the joints. A rigid stop on either path blocks further motion into it.
Gravity can backdrive the motor. **Reverse** changes the command, so a
load that still blocks the return can keep the system stopped.

This is a preview. The build checks geometry and bindings and leaves
loaded operation unchecked. Travel is imposed by the prescribed ratio.
Shaft and loop collision shapes stay at their rest pose. The model cannot
establish that threads engage, a belt grips, or a screw holds without
power. Contacts use discrete steps and collision proxies, so fast impacts
can penetrate or miss thin obstacles. Check clearances and retention
separately before relying on a design.

#### Closed-loop travel control

Optionally add [`travel_control`](examples/network_mechanism/README.md#closed-loop-travel-control)
under `shaft_network` for one directly coupled slide. The sign of the
shaft ratio times the signed lead determines which end a command targets.
At 60 Hz the controller compares the measured slide position with travel
inferred from driven shaft rotation. Both come from the same simulated
mechanism. Agreement cannot validate a real encoder or detect common errors.

Choose a positive `endpoint_tolerance_mm` below half the stroke and a
positive `min_progress_mm` smaller than the distance between the two
endpoint bands. Each reading must advance by that much toward the target
within its own `window_ticks` (1–3600), or the controller trips with
`no_progress`. Missing or invalid samples and disagreement of at least
`min_progress_mm` trigger `feedback_lost`. Contact names at cutoff help
diagnose a jam. They do not trigger the controller.

When both readings reach the target band the motor switches off and
**Reverse** is available. A load can still coast or backdrive. Leaving
the band after arrival triggers `lost_hold`. After a fault the motor stays
off until **Stop** then **Play** starts a fresh simulation. The controller
provides no physical brake or automatic restart.

### Planar linkages

Use a rigid rod to close a loop from a shaft-driven crank through a piston
or rocker and back to the mounted frame. In the [geared slider crank](examples/slider_crank/README.md)
the arm rotates continuously and the piston reverses twice per turn.
Under `shaft_network`, give the crank a direct coupling and let the
linkage determine the follower's motion.

```yaml
couplings:
  - { shaft: crank, joint: crank_turn }
linkages:
  - crank: crank_turn
    follower: stroke
    rod: connecting_rod
    crank_pin_mm: [14, 0, 18]
    follower_pin_mm: [70, 0, 18]
```

Both pin centres are in assembled coordinates at rest, in millimetres
and at the same height. Model the rod as a separate solid in place.
It needs CAD mass properties and collision shapes that leave its bores
clear. The two pins define ideal pivots. The build checks coarse bounds,
so verify that real pin and bore geometry matches both declared centres.

The crank must be a full-turn hinge on a shaft. Use an XY slide for a
piston or a second grounded Z hinge for a four-bar follower. Each follower
and rod belongs to one loop. Multiple rods can share a crank. The shaft
graph itself remains a tree. Loose contact payloads and freely moving
frames are unsupported with these loops.

The build checks reach and available travel for a full crank turn. For
a slider the rod must exceed the crank radius plus the absolute guide
offset. For a rocker the two pin circles must intersect in two distinct
points throughout the cycle. Playback follows the intersection selected
by the assembled pose. It rejects a configuration that could toggle
between branches. A slider reaching zero speed at a stroke endpoint is
normal and the crank can keep turning.

The solver differentiates the fixed rod length to find instantaneous
follower and rod velocities. Both the rod's translating mass and its spin
contribute to the changing inertia seen by the crank. The solver balances
kinetic energy change against work over a midpoint step and switches to
backward Euler near stops, reversals and stiff drives. It refines steps
when the solve fails to converge or the crank would turn over 0.02 radians.
Rapier checks collision shapes at the assembled pose. A detected obstruction
stops the shared drive, with bisection to locate the last clear pose.
The contact allowance is 0.002 mm and a thin obstacle can fall between samples.

Visual review samples the powered assembly together. Independent joint
sweeps would separate the pins, so the build evaluates the linked geometry
along the shared motion instead.

### Coordinated cycle collision

Build a repeating `shaft_network` and look for `cycle_collision` in the
checks. It covers rigid shaft trees, full-turn coupled hinges, planar
slider cranks and four-bars. The input angle advances every shaft by its
signed ratio. Tooth counts and decimal pitch diameters give rational
ratios. The least common multiple of their denominators gives the number
of driven input turns needed to return every shaft to its starting orientation.
The rod stays on its assembled branch throughout.

The build compares CAD solids in different motion groups, including
stationary obstacles and attached fasteners. A modeled belt or chain
path stays fixed. The two wheel bodies of each declared gear mesh are
excluded and listed in `gears.cycle.excluded_meshes`. Their mounted
hardware is still checked. Static assembly checks cover pieces that
never move relative to one another.

Swept envelopes can rule out a pair for the whole cycle. For remaining
pairs, an interval is clear if the gap at its midpoint exceeds the sum
of both parts' maximum possible travel from that midpoint. Bounds use
distance to the rotation axis and rates derived from rod length and
the minimum linkage leverage. Otherwise the build subdivides the interval.
A measured overlap above 0.001 mm³ fails the build. In `build/report.json`,
`gears.cycle.collision` gives the pair, driven input angle in degrees from rest,
hardware involved and volume. The angle locates one collision. Earlier
or deeper collisions may exist.

Persistent contact, failed CAD operations, exhausted refinement budgets,
scheduled or locked drives and periods over 256 turns on any shaft can
leave the result `not_checked`. A directly driven slide or limited hinge
has no repeating shaft cycle. Ordinary independent sweeps remain separate.
A pass concerns geometric interference only. Print gaps, pin fit and
retention, loaded tooth engagement, compliance, impact forces, wear and
strength require separate evidence.

For one confirmed interference, the build refines a blocked input angle
on each side of the witness and exports `gears.cycle.obstruction` to
playback. The allowed input interval from rest runs from
`high_rad − period_rad` to `low_rad`. This catches the recorded obstruction
even when both ends of a simulation step are clear. If refinement fails,
the witness itself serves as a stop. Reversing can back away. Other
obstructions can occur earlier, and playback still samples additional
contacts. Rebuild older models to include the CAD stops.

### Drive backlash

Set `backlash_deg` on a driven hinge or `backlash_mm` on a driven slide,
alongside its range. Specify the total output travel between opposite faces
of the transmission. For example, a slide with `backlash_mm: 0.6` starts
centered with 0.3 mm to take up in either direction. Omit the field or set
it to zero to keep direct engagement. Positive values require a named drive
or a drive part.

When commanded, the unloaded shaft moves at no-load speed inside the gap while the output
can move under gravity, contact and joint resistance. The motor transmits
no effort until it engages. Reversing effort can require crossing the entire
gap. A motor lowering a weight can still apply upward effort and stay engaged.
The preview uses its fallback speed if the drive has no speed rating.
With a battery, free shaft travel scales with terminal voltage up to rated
speed and with the powered fraction of the step. Shutdown stops take-up.
The winding heat check includes idle draw even when shaft effort is zero.

Engagement is checked once per physics step. Commanded take-up takes at least
one integration step (about 4.17 ms at 240 Hz before subdivision). Once
engaged, the shaft follows the output while effort keeps the same sign.
Ordinary hinge drives require less than half a revolution per step.

In a coupled transmission preview, gravity or an applied load can backdrive
an unpowered shaft. The input coasts through the gap. At either flank, the
solver shares momentum between the load and reflected shaft inertia assuming
an inelastic impact. A reversing load can release the flank. Real screw
self-locking, tooth elasticity and impact stress remain outside this model.
At stall, the display uses the driving torque ratio and reports zero mechanical
power loss. Motor heating is a separate calculation.

Continuous geared hinges use the measured rates at both ends of a substep
to count whole turns, keeping the orientation solved by Rapier. A sharp
impact within a substep can still make the turn count ambiguous.

### Joint resistance

Resistance v8 solves supported groups of passive slides together. For a
step of length h, joint mass matrix M, damping D, initial rates u, loads Q
and dry friction f, the predicted rates v minimize
`½ vᵀ(M/h + D)v − (Mu/h + Q)ᵀv + Σ fᵢ|vᵢ|` within remaining slide travel.
A seated slide transmits load to its guide. A free slide can accelerate
independently. The solver checks the residual on free, sticking and bounded
coordinates and rejects an unresolved solve. Only the brake efforts go to
Rapier, which supplies the actual limit impulses.

Moving parents use both bodies' inverse mass and rotational response.
Simultaneous passive brakes share each body's available stopping impulse.
This conservative bound can weaken braking when only one joint moves.
Uniform gravity cancels from relative drive and brake loads in free fall.
The initial floor estimate uses geometry. Later updates follow positive
upward contact impulses to the floor, including paths through loose pieces.
On a rocking base Rapier can report zero impulse on the last internal
increment. A driven hinge chain keeps its previous base support estimate
for one missed update only while a contact remains within the solver's
distance allowance. This can delay detection of separation by one update.
It does not change the floor reaction or count as payload contact evidence.
Indirect contacts, mixed chains and moving supports remain approximate.

### Checking mechanical energy

Call `sim.energy()` on a live simulation to sample translational kinetic,
rotational kinetic, gravitational and total energy in joules. The floor is
the gravity reference. Each moving rigid body is counted once. The result
excludes motor work, dissipated heat and internal deformation. A powered
assembly can gain mechanical energy legitimately.

Coupled transmission previews include each shaft's rotational energy and
the translation of gears carried along a fixed rack. During backlash take-up
the input and driven shafts can spin at different speeds. Their rates use
the same idealized clearance model as the displayed motion. These estimates
do not measure tooth impacts or heat losses.

The two-link pendulum benchmark compares the solver with an independent
estimate from successive poses and known bar dimensions. Its 2% drift
limit applies to three seconds at 240 Hz with no damping. Explicit zero
damping disables the default free-joint motor. Measure changes relative
to the energy available above the lowest pose to avoid hiding drift behind
a large constant gravitational offset.

The 30-second benchmark runs the same release at 120, 240 and 480 Hz
with 4, 8 and 16 solver iterations. Maximum drift fell from 9.37% at the
default 240 Hz and 8 iterations to 2.65% at 480 Hz and 16 iterations.
This compares energy, not agreement in joint angles over time. The optional
third argument to `createSimulation` sets `stepHz` and `solverIterations`
for experiments. The viewer and lift worker keep the protocol rate.

### Specifying resistance

The controller solves the drive limit and viscous drag at the same predicted
end-of-step speed. This matters when a drive reverses or damping can stop
the load within one step. The lift verifier checks the exported coefficients
against the design, including explicit zeros. A declared `working` load leaves
lift trials unchecked because the simulator lacks its direction and timing.

Put the coefficients inside the joint alongside its range. These example values
illustrate the units only.

| Joint | Coulomb resistance   | Viscous coefficient           |
| ----- | -------------------- | ----------------------------- |
| Hinge | `friction_n_mm: 2.5` | `damping_n_mm_s_per_rad: 0.3` |
| Slide | `friction_n: 0.12`   | `damping_n_s_per_mm: 0.004`   |

At 50 mm/s the example slide resists motion with 0.12 + 0.004 × 50 = 0.32 N.
Hinge speed for damping is in radians per second even though drive speed can
be specified in degrees per second. Supplying either coefficient selects the
resistance model and the missing coefficient defaults to zero. Set both to
zero for an ideal joint. Omit both and the bearing to keep the previous free-joint damping.
The static drive check still computes gravity alone.

Locked joints and zero-travel drives bypass resistance. The solver estimates
the force needed to stop a moving joint in one step from its carried inertia,
gravity and drive effort. Contact reactions, travel stops and parent motion
can change that force, so expect some drift in chains and on unmounted bases.
With support the brake includes the gravitational load at the joint.
A single vertical slide can rest on either end. Resistance model v10
first computes the brake effort with both bodies free. If the supporting
end would leave the floor under gravity, applied forces and joint effort,
the brake uses that free response immediately. A floor cannot pull the
stack down. This prediction omits reflected gear inertia.
In free fall both bodies share gravity.
The brake estimates the force or torque needed to hold them together under
loads on either body, accounting for their shared translation and rotation.

For a single passive hinge on a free base without loose bodies, the brake
estimates the acceleration of the pivot. On a level foot it predicts the
horizontal acceleration of the assembly with the brake held. Floor friction
opposes the predicted slip and cannot exceed the coefficient times the
normal load. The brake subtracts the moment of mass times pivot acceleration
from the load about the hinge.

When loaded contacts narrow to an edge parallel to a horizontal hinge,
the estimate includes rotation about that edge and acceleration of the
edge if friction cannot stop it sliding. Contact impulses weight the
friction of multiple feet. At startup the estimate uses the initial floor
geometry and assumes flat support. Actual contact and joint impulses
still come from Rapier. Rapid impacts, simultaneous skid and roll, yaw,
other contact paths and longer chains can leave residual brake motion.

The specified dry friction stays constant. An optional journal bearing adds
load-dependent drag. For example, inside a hinge declaration, use these
illustrative values for a shaft supported at two planes.

```yaml
bearing:
  radius_mm: 3
  friction_coefficient: 0.15
  radial_clearance_mm: 0.02
  span_mm: 12
  overhang_mm: 30
```

The drag torque is coefficient times shaft radius times the component of
carried weight perpendicular to the hinge axis. This includes supported
payload shares. A vertical shaft has no gravity-induced radial drag.
A bearing alone replaces the default free-joint damping. Avoid counting
the same loss twice when using measured joint friction. This approximation
ignores axial thrust, preload, reaction couples, acceleration and unloading
in free fall. It can misestimate drag in moving chains.

Lift reports include `bearing.<joint>.max_tilt_deg` and
`bearing.<joint>.max_runout_mm` in `solver.parameters`. Clearance is radial
(one side). Span is the distance between bearing planes and overhang is
measured beyond the nearer plane. Opposite offsets at the two planes give
a worst-case slope of twice clearance divided by span. The example gives
0.191 degrees and 0.12 mm one-sided displacement at the tip. These bounds
do not change hinge motion, contact geometry or the lift verdict.

To estimate the coefficients, isolate the guide or bearing from the drive
and measure the signed effort needed to maintain several steady speeds in
both directions. Keep load, alignment and temperature fixed. At each matched
speed magnitude, subtract the reverse signed effort from the forward one and
divide by two to cancel a constant gravity bias. Fit the resulting resistance
against speed magnitude. The intercept estimates sliding friction and the
slope estimates damping. Reserve a separate run to check predicted effort.
Record breakaway effort independently. This model uses the same threshold at
rest and in motion, so a large difference limits its usefulness. Avoid counting
guide losses twice if the actuator curve already includes the same guide.

### Lift and hold

A `held_lift_mm` scenario records motion even when only height, mass and tilt
are required. Add any of these example limits to its existing `scenario`
mapping. Choose tolerances for the task before comparing designs.

```yaml
max_lateral_mm: 20
max_base_slip_mm: 1
max_rotation_deg: 10
max_base_rotation_deg: 3
max_hold_speed_mm_s: 5
max_hold_spin_deg_s: 2
max_support_slip_mm: 2
require_contact: true
```

Lateral displacement and base slip measure the largest horizontal distance
from the starting centre of mass of the payload and the full base assembly.
Rotation is the shortest angle from the initial orientation, including yaw.
Both apply throughout the run. Hold speed and spin are maxima over consecutive
hold samples starting at the deadline tick. Shorter events can be missed.

The last two limits need a loose payload. Support slip includes separation
and measures the 3D distance from where the payload centre would be if fixed
to its support. Contact requires a positive upward normal impulse from the
named support on the last solver substep of each tick, including the lift.
A single unsupported tick fails this criterion. Brief unloading and numerical
jitter can also cause a missed impulse. Inspect `unsupported_steps` before
drawing conclusions about retention.

The worker refuses runaway trials as `not_checked`. Each tick it compares
kinetic and absolute total mechanical energy with ten times the sum of
initial absolute energy, 1 mJ, accumulated positive external work and elapsed
time times the sum of each drive's stall effort times no-load speed in SI.
This generous numerical guard does not certify
energy conservation or physical accuracy.

## Tipping bench

The [tipping comparison](../packages/workbench-viewer/src/tipping.ts) uses
two uniform square blocks on a level table. The free base is 60 by 60 by
40 mm and weighs 388.8 g. The loose load is 30 by 30 by 20 mm and weighs
48.6 g. These are nominal fixture specifications. No observations ship
with the comparison.

From `packages/workbench-viewer` run this prediction in PowerShell.

```powershell
'[[-3,null],[-1,null],[1,null],[3,null]]' | vp exec node src/tipping.ts
```

For the 12-release bench test, print the [worksheet](examples/tipping/worksheet.md)
and follow the [measurement guide](examples/tipping/README.md). The session
format uses measured dimensions and masses. The short array above uses the
nominal fixture and reports null for missing observations.

## Coupled hinge integration

On a fixed parent the servo controller uses rigid load inertia for its
gains. A moving hinge parent generally uses the reduced inertia of the driven
subtree so that an independently swinging tip does not amplify the
velocity correction. Gravity compensation still uses the carried load.
The solver estimates relative inertia I from the driven response and
parent angular mobility. The feedback inertia is at
most `I / (2 k h)` for gain k and step h. This bounds the velocity feedback
impulse by the momentum needed to remove the estimated speed error.
External impulses can still backdrive the joint. A free base with an
active hinge uses at least 960 internal steps per second. For a powered
hinge with a directly attached passive end hinge, or a powered slide with a
passive end slide, the motor speed limit and resistance estimate use the
predicted free response. With parent and child inertia terms A and B,
cross term C and applied loads G and H,
eliminating child acceleration gives A - C squared / B and G - C H / B.
For hinges the cross term includes the centre-of-mass velocity product and
the rotated inertia tensor. For slides it uses the shared mass times the
axis dot product. Loose loads contribute through their estimated vertical
support shares. Independent end joints contribute separately.

On a free base, a powered hinge carrying another joint integrates the
motor impulse under a constant request, estimated inertia and external
load over each force update. In the requested direction, the uncapped
effort is `u = stall × (1 − speed / noLoadSpeed)`. With `tau = I × noLoadSpeed / stall`,
the equation is `tau × du/dt = −clamp(u, 0, cap) − external`, where the cap
is the lesser of the request magnitude and stall torque. The solver
integrates the constant and exponential segments up to each crossing.
It retains the implicit estimate during loose payload support and with
nonzero drive friction or damping. Changes in contact or load during the
step can still invalidate the constant-load approximation.

The estimate includes explicit end-joint resistance. When gravity or an
external load pushes a passive end hinge toward a stop on a free driven
chain, the rigid-load estimate starts within 0.001 rad of the stop.
Other joints use the larger of one step of travel and 0.001 rad or 0.001 mm.
For a pair of coaxial hinges on a free base, motor acceleration can load
the end stop even when gravity produces no torque. For a direct drive
without backlash or a loose supported payload the controller estimates
the relative momentum after one update as `B × rate + h × (H − C × acceleration)`.
Only motion into the stop counts as compression. When seated, feedback
uses the common angular speed estimated from angular momentum.

For an unmounted direct drive with one offset, parallel passive hinge and
no loose bodies, the estimate uses the absolute spin of each link to
include centripetal acceleration of downstream pivots. It treats a flat
foot as fixed, allows rotation about a loaded edge and eliminates common
translation and rotation in flight. With these base motions eliminated,
the seated trial projects shoulder speed to `rate + C × elbowRate / A`.
The relative momentum after one step is
`(B − C² / A) × elbowRate + h × (H − C × (motorTorque + G) / A)`.
The stop can carry compression only. The controller keeps its rigid
gain during release, subject to the same feedback impulse bound using
the reduced inertia. The motor speed limit uses the load and inertia
for the predicted stop state.

This planar drive estimate assumes a nonsliding support. It omits the
default weak Rapier damper, impacts and out-of-plane coupling. Supply
limits can change the trial torque after the stop prediction. Deeper
branches and mixed joint types keep the existing approximations.
Rapier integrates all bodies and resolves the actual impulses and release.

Static balance and gravity holding checks bound simultaneous travel for up
to three moving axes. Each hinge arc is enclosed by its endpoints and the
intersection of their tangents. Combining these bounds with slide endpoints
encloses both the gravity load and the projected centre of mass between poses.
Balance uses the footprint of fixed supports for this bound. A candidate
tip must also fail at a reachable pose with moving contacts included.
The reported clearance is the closest sampled margin. Unresolved margins,
ambiguous groups and larger chains leave the check incomplete. Floor
penetration is still sampled. Static balance cannot establish dynamic
stability, collision clearance or sufficient effort to start moving.

The shared motion protocol separates physical gravity, controller gains,
numerical settings and model versions. The engine checks reported settings
before accepting lift measurements. The [input evidence guide](README.md#calibration-evidence-and-sensitivity)
explains how defaults and source declarations affect approval.

For powered hinges carrying another joint, the four experiment rates
(120, 240, 480 and 960 Hz) update forces at the following internal rates
unless a separate constraint requires more subdivisions.

| Base    | Force updates per second | Rapier time increments per update | Constraint passes per increment |
| ------- | ------------------------ | --------------------------------- | ------------------------------- |
| Mounted | 1080, 1200, 2400, 2880   | Selected iteration count          | 4                               |
| Free    | 2040, 2160, 4320, 4800   | 4                                 | Selected iteration count        |

The default iteration count is eight. The 480 Hz refinement doubles
the force update rate of the 240 Hz run. On a free base, increasing
constraint passes keeps the time increment fixed. Otherwise very small
float32 position updates can change whether the base appears supported
after an elbow impact. Controller sampling still uses its original clock.
Slide limit and position comparisons allow for float32 projection error
along the guide. Recorded positions keep the original reading.
Limit switch margins remain in mm or degrees. These worlds use decimetres, 0.01 mm
allowed contact error and an error reduction parameter of 0.46.

### Changing floor support during tipping

A rocking foot can land on its opposite edge before the next floor contact
update. The solver checks the vertical velocity of each base hull vertex
using the body's translation and spin. An edge moving down by more than
0.01 mm per nominal step triggers refinement when it is within two steps
of the floor. This predicts when to resolve contact. Support still depends
on geometry and contact impulses.

On a free driven chain without loose bodies, an approaching floor edge or
elbow stop triggers half steps through the following nominal update. The
solver halves the contact allowance to 0.005 mm and uses at least 32
constraint passes during this interval. Sampling and controller clocks
stay unchanged. On an isolated rigid assembly only the floor can collide,
so the solver can instead extend its contact prediction distance by the
estimated approach, including gravity. For this assembly the solver limits
steps to 1/480 s while pitching or rolling. Near an impact it refreshes
contacts at least 1920 times per simulated second and resolves friction
and normal impulses together over 32 constraint passes per increment.
Advancing time several times on the same contact set can dissipate too
much energy and underestimate the friction impulse at a changing edge.

The prediction assumes the current velocity persists until the next
update. A sudden torque, a second impact or a near miss can change which
edge carries the load. The default and refined runs can agree even when
finer timing changes the outcome. For sensitive designs, compare the
support sequence and the spread of peak heights across resolutions.

### Impact energy and restitution

CAD surfaces default to zero normal restitution. A rocking body can still swing
back because it retains angular momentum about the incoming edge. For a
uniform rectangular block of half-width b and half-height h, assuming no
slip, angular speed immediately after landing is
`1 − 3b² / (2(b² + h²))` times the incoming speed. The fraction of kinetic
energy retained is the square of that ratio. Compare turning points using
potential energy above the upright pose. Sliding, separation and other
contacts invalidate this simple reference.

The `rapier_sliding_impact` and `rapier_gripping_impact` benchmarks start
a 1 kg solid sphere exactly at contact with a plane. The incoming normal
and tangential speeds are both 2 m/s. With normal restitution 0.5, the
outgoing normal speed is 1 m/s and the normal impulse is 3 N s.
Friction at coefficient 0.1 transfers 0.3 N s. At 0.5, only 4/7 N s is
needed to stop slip because part of the impulse spins up the sphere.
The benchmarks check rebound, translation, spin and retained energy.
They isolate the contact law by using one time increment and varying
constraint passes. They do not validate bounce at arbitrary impact times.

For a free assembly, set `simulation_floor_restitution` in
`design.yaml` to a number from 0 to 1. This experimental coefficient applies
to the assembly and floor as a pair. The assembly can be rigid or have one
passive hinge without a bearing model. Either side of the hinge can land
first. The runtime refuses body mass ratios above 10 to 1 because repeated
impacts with large mass contrasts can generate spurious energy. Positive
values are also refused for powered or locked joints, slides, loose payloads,
transmissions and mounted designs. Omitting it or specifying zero retains
the original inelastic contact solver. Use measured values for the actual
pair and speed range when comparing to hardware.

For example, a centred force of 19.62 N upwards on a 1 kg block for 0.1 s
gives a launch height of 98.1 mm. With `simulation_floor_restitution: 0.5`
the first two rebound heights should be 24.525 and 6.131 mm. These are
displacements above the resting pose. For a flat, vertical landing the
speed ratio is the square root of the fraction of energy retained above
that pose. With rotation, compare normal velocities at the contact point.

The solver tracks the incoming edge as well as the existing support.
For a rocking rectangle with a sticking edge and restitution e, conservation
of angular momentum about the new edge gives an outgoing angular speed
ratio of `1 − (1 + e) 3b² / (2(b² + h²))`. The outgoing normal speed at
the new edge is e times its incoming speed. The old edge can lift off.

For a flat landing without spin, surfaces within 0.002 mm of the floor
can share a single impulse if they have uniform friction and the required
centre of pressure falls inside the supporting polygon. This also covers
vertical translation through both mass centres and the hinge. For offset
hinges, tipping or mixed friction, Rapier solves the contact and joint
impulses together. Substeps continue through the unused part of the tick.
Hinged impacts within 10 microseconds of a step boundary may be grouped
with it to avoid amplifying joint position error.

Rebounds estimated below 0.01 mm under gravity are treated as inelastic to
limit chatter. The predictor uses instantaneous angular velocity and the
assembly's translational acceleration. Fast rotation, several edges
striking in quick succession, and very small repeated bounces remain
sensitive to resolution. The analytical tests establish numerical behavior
for those fixtures only. They do not calibrate any material.

### Rolling contact experiments

The original control cases remain in the accuracy sweep. Two additional
raw Rapier trials roll spheres of 100 and 30 mm radius with zero allowed
penetration allowance. The resolved trials refresh contacts on each time
increment (4320, 4800, 5760 or 7680 Hz) and vary projected Gauss-Seidel
passes at fixed geometry. Both track peak slip throughout the run as well
as final slip. Tests include a 60° slope where the required friction ratio
is (2/7) tan(60°), still below 0.6. This profile is specific to smooth
spheres. Faceted CAD hulls and stacks retain their own contact settings.
The changed benchmark hash requires a fresh baseline for comparisons.

For a hardware check, use the [arm trace comparison](examples/robot_arm/HARDWARE.md)
with a matching GLB, independent trigger and recorded uncertainty bounds.
The sweep alone provides no physical validation.

## Compound collision shapes

A trusted part's `model.py` can optionally define `collision_parts()`
returning a list of 1 to 24 solids in the same local mm frame as
`build()`. See the [arm pad](examples/robot_arm/forearm/model.py) and the
[segmented robot bearing](examples/turning_robot/base/model.py).
Keep each solid convex. The rebuild tessellates each solid separately,
accepts 4 to 1024 unique points per shape and checks finite coordinates
against the CAD bounding box with 0.1 mm allowance. The separate proxy
check samples the CAD surface for coverage. It cannot establish exact
fit or convexity. A concave proxy fills its own recesses.

Each dynamic piece uses one convex collider per point set. When all eight
axis-aligned bounding corners are present, a native box avoids sensitivity
to hull triangulation. The original CAD mass, centre and tensor attach
once across all colliders. Support can come from any of the piece's
shapes. Mounted pieces use the same supplied proxies as free pieces.
The load calculation sums support impulses across every payload collider. Parts without
proxies retain the original behavior. Rebuild before playback to update
the GLB. Compare new sweeps separately because the model hash changes.

## Loose payloads

The current solver uses continuous collision detection for jointed and loose
bodies. For driven slides, the solver estimates travel per tick from
the target speed and projects the moving parts onto the slide axis.
It aims for at most half the narrowest projected width per integration
step, capped at 32 steps per tick. The worker reports `substeps_per_tick`.
Lift measurements still sample once per tick, so a shorter transient can
go unrecorded. Subdivision can increase runtime for thin, fast parts.

Mounted mechanisms with an ungeared slide use at least four substeps per
tick regardless of scheduled pushes. Freestanding mechanisms use the same
minimum when driving an ungeared slide, so motor feedback can respond to
floor contact and recoil within the tick. For an ungeared slide attached to a
fixed frame, the solver sweeps the slider's collision shapes against the
frame in both directions. Axis-aligned boxes use swept coordinate intervals.
At initial contact the sweep distinguishes compression from withdrawal.
The solver discards a candidate hit when a plane
parallel to the slide separates the shapes throughout travel. Gravity, motors
and direct pushes use the same stops. If a step passes the first stop, the
solver projects the slider back to contact and removes velocity into the stop.
It restores the pose and velocity constraints of each descendant in order
from parent to child. A carriage on a transverse slide can still move along
its guide. Repeated compression at the stop produces no rebound.
Assisting pushes reaching a mechanical slide limit use the actual distance
to the stop for work, even when both endpoint speeds are zero.
Removing inward momentum triggers the contact switch for the struck pair
during that control tick. This inelastic correction
does not estimate impact stress. Geared outputs, moving frames and rotation
are outside this sweep check.

Finite hinges attached to a fixed frame get a separate check after each
solver step. Beyond float32 roundoff, the solver restores the hinge to its
stop, removes relative speed into the stop and restores descendant poses
and rates in joint coordinates. Continuous hinges keep their full turns.
This correction does not sweep the rotating geometry.

For a passive end hinge carried by another moving joint, the solver
estimates time to the stop from closing speed. It splits the force update
near impact and briefly constrains relative speed to zero in Rapier,
so the parent and child share the reaction. The constraint releases after
one integration interval. The solver uses at least 32 internal constraint
passes near impact. Short splits can amplify residual anchor errors,
especially in powered chains. Powered branches therefore resolve splits
down to 1/16 of an update and leave motion up to 0.001 rad per update to
the ordinary limit. Passive branches use 1/64 and 0.00001 rad.
These are numerical resolutions. Acceleration, multiple contacts and
slow approach can still cause early arrest, overtravel or rebound.

Loose bodies use an initial bounding-box estimate of the drop distance
to refine impact timing. Overlapping bounds can underestimate a drop.
Before the first step, a mounted passive brake estimates support from
touching collision shapes and their upward normals. Later steps use the
preceding step's contact impulses, so contact changes can lag one step.
The brake uses the combined momentum of the tray and the supported share of
the payload's vertical motion. A light tray and heavy load can briefly move
in opposite directions as the solver resolves contact.

Mounted passive slides with vertical travel and dry friction use the chain
contact tolerance and extra solver passes when loose parts are present.
The solver refines the timestep using the potential acceleration of the
tray under the brake reaction. Higher-rate trials retain at least the
default refinement. If the estimate exceeds 32 substeps per tick, extra
contact iterations help transfer the load. Extreme mass ratios still need
a convergence check.

Small closed convex mounted meshes (up to 128 triangles) use solid hulls
even for a stationary or hinged assembly. Open, concave and more complex
mounted meshes keep their triangles and can miss a part entirely inside
the shell. Supply explicit convex collision hulls to represent solid regions
in those cases. Fast rotation, gravity-driven motion, and speeds
above the target can still cause missed collisions.

Separate stops can share the same bodies as a joint. Only
collider pairs already penetrating by at least 0.1 mm at startup are excluded
for the entire run. Startup also checks pieces fused into one body when
a lock has changed their relative pose. Pieces moved together retain their
original rigid interfaces. A stop inside the same excluded collider can still be
missed. Model distinct stops as separate parts. In each lift report,
`solver.excluded_contacts` lists the excluded pairs and their approximate
initial penetration in mm. A null part denotes the floor. The list describes
collision shapes, which can fill empty space in a concave CAD part. It
does not imply the actual parts intersect. Exclusions at either rate
turn an otherwise passing lift into `not_checked`. Clear the initial
overlaps and rerun. Definite failures remain failures.

For each axis where the assembly centre is farther from zero than its own
span, the solver uses a local origin near the assembly. On a free base
the floor sets vertical zero. The same shift applies to joints, collision
shapes and force application points. Returned motions are transformed back
to the CAD frame. Hull inertia is evaluated near each part before scaling.
These steps cannot restore precision already lost in imported vertices.

Scenes with loose payloads, ungeared slides or coupled powered hinges use decimetres inside Rapier to preserve contact
points near small support edges. Other scenes use metres. All scenes use
an infinite horizontal floor at the lowest initial point. The old large box
produced extreme impulses in the free-standing arm. Drive calculations
remain in SI. The scale changes how the solver resolves collisions throughout
the assembly. Treat post-impact trajectories and tipping angles as estimates
until compared with hardware.

To let the example cup lift off, slide or tip independently, add `contact: true`
to the `cup_on_forearm` connection in a copy of the robot arm design.

```yaml
- id: cup_on_forearm
  put: cup
  onto: forearm/face:cup_pad
  contact: true
```

The placed piece must be a single modeled part with no children and no other
connections. Placement sets its starting pose. In physics playback and lift
trials it moves as a separate rigid body. Its weight reaches the guide through
contact impulses. The drive estimates vertical load from each payload's
share of upward normal impulses supplied by the moving assembly on the
previous step. It follows support through stacked loose bodies and divides
the weight across supports according to their upward impulses. Each load
contributes gravity, vertical inertia and the vertical component of applied
forces. Support transmits compression through the stack and releases when
an upward force unloads a branch. The prediction uses the center of mass
and omits extra moments from off-center pushes. Cyclic support paths in wedged piles are cut
when they revisit a body, which can underestimate the load. Tangential drag
and the exact acceleration of rocking payloads remain outside this estimate.
In unmounted scenes where loose pieces overlap in plan at different heights,
the solver uses at least eight internal constraint passes to transmit forces
through the stack. Free powered chains retain their separate refinement grid.
The static checks and manual joint positioning still use the assembled pose.

An attached joint load contributes a rigid point mass at its local `at_mm`
in preview and inspection, including the parallel-axis inertia shift. It has
no collision surface. Use a separate physical piece for scored payload trials.
Passive mounted slide chains account for constrained descendant loads.
A mounted passive hinge carrying direct passive slides also accounts for
centrifugal force and changes in rotational inertia as the slides move.
Deeper rotating chains, driven chains and freestanding mechanisms still
approximate joint reactions.

Battery-backed motors must have a feasible rated power curve. The per-step
work limit uses available electrical power less modeled winding losses and
the predicted axis speed before contact impulses. A current-only supply lacks
the voltage needed for that check.

Freestanding mechanisms outside the coupled hinge solver use zero penetration
allowance and an error reduction parameter of 0.8 to establish floor support
from the first step. These are numerical settings. Scored slip limits require
agreement within 1 mm across rates, even if both meet the requested threshold.

Set `surface_friction: 0.3` on a physical part in its subsystem YAML to
override the default coefficient of 0.5. Rapier averages the two surfaces.
The floor remains at 0.5. To reproduce a measured pair coefficient, set
both contacting parts to that value. This is separate from joint friction.

### What keeps a hinge attached?

An ideal hinge in playback removes all axial motion, even if the physical pin could slide
straight out. The CAD build tests this separately in `hinge_retention:<id>`. Give a captive
hinge a positive `max_axial_play_mm` in millimetres from the built position in **each**
direction. This is a limit on one-sided travel. It differs from total end play.

At each sampled angle the checker freezes other joints and pulls the moving assembly
along both directions of the shaft. Opposed planar faces must overlap over a positive
area within the allowed travel. A clear path beyond the limit fails. Ambiguous surfaces,
missing parts and an unavailable independent motion sweep leave the result unchecked.
This does not test twisting while pulling, tipping the pin, assembly order, manufacturing
tolerances, fastener or adhesive strength, or capture between sampled angles.

Without a specified limit, an unfastened hinge with an independent motion sweep is
screened for straight withdrawal if passive or located by a round face. A clear escape
leaves an open question because some parts lift off intentionally. Finding both stops
in this screen establishes no play tolerance. For a drive specified only by an axis,
declare the limit and model the interface to check capture.

### Collision shapes in playback

For a free-standing assembly with one passive hinge and a passing CAD motion sweep,
the preview can retry a rejected initial overlap by splitting the default hulls around
the pin and socket or across an adjacent part. It checks radial clearance and reruns
contact detection at the same pose. Declared proxies, loose parts, drives and loaded
experiments are outside this recovery path. The scored lift solver never uses it.
A single unloaded vertical pivot at rest can start asleep when the projected combined
mass centre lies strictly inside the base support polygon. Use the pose slider to turn it.

Moving parts default to solid convex hulls. A hollow cup then behaves as a solid envelope. Initial penetration
of at least 0.1 mm involving a loose body stops the simulation. The solver can
introduce small rotations even on a horizontal surface. Check retention and
friction on hardware before relying on a successful lift.

Without this option, resting pieces move as if fixed. Both forms of unfastened
support leave an open question on the payload path.

Before trusting generated code, give that child separate permissions: read-only
inputs, no network, bounded CPU and memory, and no write authority beyond its
results. Keep release identities, reference suites and held-out measurements
outside its write authority.
Recompute proposed results under an independent evaluator before promotion.
Never promote a model on its own reported score.

The next extension point is a new validated model specification and an explicit
numeric lowering step. Add symbolic expressions only with dimensional checking
and a bounded operator grammar. Custom kernels and external solvers need those
permissions first. Then another solver can answer the same `alberti.lift` request. The protocol id, the echo and the refusals are the
contract, and a protocol id a side does not speak is refused, not guessed at.
Add material, constraint and solver interfaces when a second concrete
implementation needs them. Future vectorized or compiled
backends can consume the same numeric columns and return independently checked
measurements. Keep these services independent of the model provider.
