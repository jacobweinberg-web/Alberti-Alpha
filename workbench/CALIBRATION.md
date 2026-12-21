# Actuator calibration

For real measurements outside the actuator fit, see [published bench comparisons](#published-bench-comparisons).

To check a sensor before fitting, use `tcad physics calibrate speed-check counts.json`.
The [paired shaft measurements](examples/actuator_calibration/SPEED.md#paired-shaft-measurements)
include a reproducible example and instructions for comparing two counters.

Fit the ratings of linear drive v1 (see "Alpha drive model" in [PHYSICS.md](PHYSICS.md))
to load and speed measured on one real actuator, and see how well the fitted line predicts
measurements it never saw. The result is experimental. It never sets
`engineering_verification`, never feeds a build report and never changes the verifier.

## Try it

From `workbench/engine`, with a new output directory each time:

```sh
uv run tcad physics calibrate fit ../examples/actuator_calibration/synthetic_servo.json --out ../lab/servo-01
uv run tcad physics calibrate replay ../lab/servo-01 --expect-sha256 <evidence_sha256 from the fit>
```

`uv run python -m alberti_physics calibrate ...` does the same without loading the CAD
modules. Both commands print JSON. Only the fit writes `calibration.json` (every sample, the fit, provenance) and
`calibration.svg` (speed against load with the fitted line, fit samples blue, held-out red).
The command exits 0 when every held-out trace is within the declared tolerance, 1 when one
is not, and 2 for refused input or a replay mismatch.

The example is **synthetic**: `make_synthetic.py` invents a servo whose speed falls slightly
faster than a straight line, adds noise and writes the JSON. It measures no hardware. Its fit
recovers about 10.6 kgf cm stall against the invented 11.5, because a straight line cannot
follow the curve near stall. The held-out trace beyond the fit loads shows that error.

## Measuring a real actuator

Hold the supply and gearing fixed and record them in `actuator.conditions`. At each load
(weights on a lever of known length for a hinge, a hanging mass for a slide), let the
output reach a steady speed and record load and speed in the units you declare. Group the
readings into traces, one per sweep or session. Cover the anticipated working loads.
Reserve new runs at those loads to check repeatability and at intermediate loads to check
interpolation. Keep each physical run on one side of the split. **Choose the held-out
traces and limits before fitting.** Changing them after seeing the result turns the
comparison into a second fit.

Use `held_out_tolerance_speed` for the absolute limit. An optional
`held_out_tolerance_pct` of `10` also requires each absolute miss to stay at or below
10% of that sample's measured speed. Both limits apply. At zero measured speed the
percentage condition requires zero predicted speed. Omit the percentage condition
if the measurement has only an absolute error budget near zero.

This small example uses invented numbers. For a real experiment, replace the
readings and source fields together and retain the original instrument logs.

```json
{
  "protocol": "alberti.calibration/1",
  "actuator": {
    "kind": "hinge",
    "name": "Example hinge",
    "conditions": "6.0 V bench supply, horn only"
  },
  "source": {
    "synthetic": true,
    "description": "Illustration of the measurement format",
    "instrument": "None",
    "recorded": "2026-12-14"
  },
  "units": { "load": "kgf cm", "speed": "rpm" },
  "held_out_tolerance_speed": 3.0,
  "held_out_tolerance_pct": 10,
  "traces": [
    {
      "id": "sweep-a",
      "role": "fit",
      "samples": [
        { "load": 0, "speed": 61.2 },
        { "load": 2, "speed": 50.6 },
        { "load": 4, "speed": 39.8 }
      ]
    },
    {
      "id": "sweep-b",
      "role": "held_out",
      "samples": [
        { "load": 2, "speed": 51.1 },
        { "load": 3, "speed": 44.7 },
        { "load": 5, "speed": 34.3 }
      ]
    }
  ]
}
```

Units are explicit. A hinge takes `N m`, `N mm`, `kgf cm`
or `ozf in` and `rad/s`, `deg/s` or `rpm`. A slide takes `N` or `kgf` and `m/s` or `mm/s`.
Loads and speeds are magnitudes along the drive's push: load opposes it, speed follows it.

## What the fit does

Ordinary least squares of speed on load over the pooled `fit` samples gives no-load speed
(the intercept) and stall (where the line reaches zero). Held-out traces never enter the fit.
The fit and limit comparisons use fractions of the parsed numbers' decimal representations
in the declared units. This avoids losing a small difference or bound during SI conversion.
The report converts ratings and regression statistics to SI.
Each trace, fit or held-out, gets its own RMS, largest and mean speed error, in declared units
and SI, against `no_load × clamp(1 − load / stall, 0, 1)`, the steady speed the viewer's
drive law gives under a constant load. A trace that reaches loads outside the fit range is
marked, because its error then tests extrapolation. `design_drive_fields` restates the fit in
the design's drive fields (`torque_n_mm` and `speed_deg_s`, or `force_n` and `speed_mm_s`);
copying them into a design is the user's choice.

The CLI and `tcad_calibrate` both report `load_coverage`. It groups held-out samples at
exact fit loads, between them and outside their range. Each nonempty group shows count,
RMS error, maximum absolute error, signed bias (predicted minus measured) and misses
against the chosen limits. A sample exceeding both limits counts once in `over_tolerance`.
These are sample-weighted, nominal comparisons. Repeating a test at a known load cannot
show what happens at an unmeasured load, at startup or at a different duty setting.

Input is refused (exit 2) with unknown fields, non-finite or negative numbers, a unit the
actuator kind does not take, duplicate trace ids, no fit or no held-out trace, fewer than three
fit samples or a single fit load, a stalled (zero-speed) fit sample, more than 256 KiB, or fit
samples whose speed does not fall with load. Stalls belong in held-out traces, where the clamp
predicts them.

## Provenance and replay

The archive records the input's sha256, the parsed measurements, the source's `synthetic`
flag, the sha256 of `calibration.py`, and the Python and pydantic versions. Keep the returned
`evidence_sha256` elsewhere. Replay checks the digest and the code identity, refits from the
archived measurements and re-renders the plot; it never writes. It cannot show that the
archived measurements match the original file or the hardware. Keep the raw file with the
archive and compare its sha256 with `input_sha256`.
Replay older archives with their original checkout and runtime. Changing the calibration
source invalidates the replay fingerprint even when an input uses only the absolute limit.

## Held-out measurement uncertainty

Before fitting, optionally add a top-level `held_out_uncertainty` object.
Supply `load` and `speed` as nonnegative absolute bounds in the declared
units, plus a `reference` identifying their basis. Use bounds that cover
every held-out reading. Zero asserts an exact quantity. Leave the object
out when the bounds are unknown.

For each sample the engine evaluates the fixed fitted curve at both load
extremes and compares the resulting prediction interval with the measured
speed interval. Both inputs have a lower limit of zero. Each held-out
trace reports lower and upper bounds on its largest absolute speed error
in `bounded_error`. These are worst-case intervals, not confidence levels.

`physical_evidence.status` is `within` if all allowed values meet both applicable
limits, `outside` if at least one sample cannot meet them for any allowed values,
and `unresolved` otherwise. The percentage limit varies with the possible measured
speed throughout its interval.
Unbounded measurements give `missing_bounds`. Synthetic data always gives
`synthetic`. The CLI exit code still reports the nominal comparison only.
Bounds cover the recorded samples and conditions only. They exclude fit
parameter uncertainty and do not establish accuracy between samples.

## Limits

Steady state only: no acceleration, inertia, controller, backlash, compliance, supply sag or
heating. One straight line per actuator and condition; a curve near stall shows up as
held-out error, not as a better model. No uncertainty is propagated into designs, the
regression's standard errors aside. Passing the held-out tolerance says the line matched these
readings, not that the actuator suits a design. The law version is pinned to
`LINEAR_DRIVE_VERSION` in `packages/workbench-viewer/src/drive.ts` by a test; a new drive law
needs a new calibration protocol.

## Published bench comparisons

These exploratory comparisons do not change build verdicts. Run from the repository root.
The datasets below use [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
Keep the credits and descriptions of changes with derived data.

### Friction and edge compliance

[Contact calibration](examples/tipping/contact/README.md) includes a
measured rubber contact, a separate sliding benchmark and preloaded
compression cycles. Reserve entire physical runs for checking errors.

### Stainless cantilever

Gonzalez-de-Leon, Nastri, Arrayago, Montuori, Piluso and Real,
[experimental cyclic bending data](https://zenodo.org/records/10829958),
[experiment description](https://doi.org/10.1016/j.tws.2022.109969).
[S1_L1.csv](examples/cantilever/S1_L1.csv) transcribes B4:C120 of sheet S1_L1
from the workbook (SHA-256 `26065e56a3923add82c988876037fa5e50991eecc5c2e8c2ad636b3e2b430673`).
The CSV adds workbook row numbers and column names. It covers 117 samples
of initial loading, excluding unloading and subsequent cycles.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/cantilever/compare_measured.py
```

The 16-element beam uses a 1650 mm span and the major-axis second moment
of a nominal 120 x 80 x 6 mm hollow rectangle with sharp corners. The solid
substitute matches bending stiffness only. We assume 200 GPa and a perfectly
fixed end. Do not use its mass, modes or plastic response for the tube.
At 2647.7 N the predicted displacement was 4.524 mm and the measured value
was 5.962 mm. RMS error was 0.804 mm across the ramp, 13.45% of the measured
displacement range. This is one specimen, with no independent holdout.
The original result stays at the top level for comparison. Under `diagnosis`,
`published_section` uses the [paper's Tables 1 and 2](https://upcommons.upc.edu/bitstreams/5b018c01-3dd3-4f30-9cf7-98a91b3eb37f/download#page=21).
The outer corner radius is 20.1 mm. Assuming a uniform wall gives an inner
radius of 14.1 mm. Flats use 185.778 GPa and corners 185.360 GPa. We sum
their individual bending rigidities. No displacement samples set these values.

| Model                                        | Initial ramp RMS error (mm) | Later cyclic RMS error (mm) |
| -------------------------------------------- | --------------------------: | --------------------------: |
| Nominal sharp section                        |                       0.804 |                       1.071 |
| Nominal with approximate web shear           |                       0.778 |                       1.053 |
| Rounded section at 200 GPa                   |                       0.358 |                       0.816 |
| Rounded with published material properties   |                       0.129 |                       0.755 |
| System compliance fitted to the initial ramp |                       0.068 |                       0.751 |

The published section predicts 5.696 mm at the ramp endpoint. The later
[cyclic records](examples/cantilever/S1_L1_cycles.csv) come from B121:C3000
of the same sheet, with added row numbers, headers and decimal reformatting.
The fitted model uses only rows 4 through 120. Its slope includes fixture and
measurement effects. Never substitute it for a material property.

Rows 494 and 742 report zero force with 0.0791 and 0.933 mm displacement
respectively. A single elastic slope cannot reproduce both. Section 2.4
describes subtracting base translation. The workbook does not establish
whether that correction was applied. Resolve sensor offsets and fixture
motion before assigning the difference to material hysteresis.

### Sliding friction

Download the original COF archive from Jebali, Gennesseaux and Kane's
[steel/rubber pin-on-disc experiments](https://zenodo.org/records/14959103).
The script verifies its SHA-256 before reading the 12 traces. It does not extract files.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_friction.py .\COF_measurements_pin_on_disk.zip
```

For each trace separately, fit friction force = coefficient times measured
normal force by least squares over 5 to 215 seconds, then predict from 215 to
425 seconds. Each interval includes its start and excludes its end. RMS error
divided by mean absolute test friction force ranged from 2.24% to 13.41%.
Add `--rapier` for the [sliding friction bench](examples/tipping/README.md#sliding-friction-bench).
It tests the contact solver on a guided slider at two resolutions. Neither
comparison establishes breakaway friction or transfer to a new experiment.

### Geared DC motors

The [two motor comparisons](examples/actuator_calibration/README.md) use
[published lift trials](https://data.mendeley.com/datasets/2rkpsss6fd/2).
Both fits overpredict heavier-load speed. Ten of 42 reserved trials miss
by more than 10%. Each motor misses the 40 rpm screen once. Further
testing needs controlled terminal voltage and additional load levels.

### Follow-up experiments

- [Voltage comparison](examples/actuator_calibration/README.md) separates
  forecasts made before a lift from estimates using measurements during it.
- [Surface profiles and breakaway](examples/tipping/README.md#simulated-breakaway)
  separate fitted sliding friction from assumed static friction.
- [Repeated loading](examples/cantilever/README.md#repeated-loading-and-support-motion)
  compares a linear fit with a model that remembers previous forces.
- [Pulley lift](examples/pulley_lift/README.md) compares the shared simulation
  with encoder travel in separate 90% duty trials.
- [Load coverage and low-speed errors](examples/pulley_lift/README.md#load-coverage-and-low-speed-errors)
  compare 80% and 50% PWM runs. Check the encoder bandwidth caveat before using
  any speed or distance from these two motors.
- [Startup and load pickup](examples/pulley_lift/README.md#startup-and-load-pickup)
  compare acceleration and drum winding across 41 reserved lifts. The fitted
  pickup helps one motor at low duty. It cannot establish when the weight moved.
- [Speed checks](examples/actuator_calibration/SPEED.md) use the motors'
  electrical channels and test paired tachometer and encoder counts on a
  separate gearbox. The original speed scale remains uncertain.
- [Cam and follower](examples/actuator_calibration/CAM.md) predicts a
  separate encoder's linear travel from measured shaft rotation in 1,580
  reserved runs. Resolving contact events on filtered shaft data reduced
  discrepancies over 1 mm RMS between 480 and 960 Hz from 51 to zero.
  Measured error averaged 1.96 mm and release counts still differed in 462 runs.
- [NIST linear stage](examples/actuator_calibration/paired/README.md) compares
  encoder travel with integrated carriage acceleration over 300 strokes.
  Bias drift makes slow strokes particularly uncertain. The laser reference
  was recorded in separate runs.
- [Dry polymer on steel](examples/tipping/REPEATS.md) tests transfer between
  groups. The fitted coefficient overpredicted mean sliding force in all
  four records of the reserved group.
- [Limestone rocking](examples/tipping/ROCKING.md) covers 135 records
  (134 distinct). Inferred support arms captured 37 of 50 increases in
  opposite peak angle at 240 Hz, with 10 false increases and three false
  overturns. [Contact compliance](examples/tipping/compliance/README.md)
  increased the error on these tests. Keep these effects experimental.
- [CAD rocking](examples/tipping/GEOMETRY.md) predicts asymmetric returns
  using actual solid geometry and declared densities. [Input variation](examples/tipping/VARIATION.md)
  can leave the predicted outcome unresolved. The example tolerances are
  illustrative. The limestone records lack measured support profiles.

### Remaining evidence

- Record synchronized shaft speed, terminal voltage and actual load height
  through startup on the same lift. Independent timing would test the shared clock.
- The [overhang test](examples/tipping/README.md) still needs physical releases.
  Free rocking alone cannot check a tipping threshold or breakaway friction.
- [Baxter trajectories](https://zenodo.org/records/17035193) are a lead for
  joint dynamics. Confirm model parameters, timing and reuse terms first.
  The [cup lift](examples/robot_arm/HARDWARE.md) still requires matching hardware.
- Mass and balance, pendulum timing and free fall still need independent
  measurements paired with known geometry and initial conditions.
