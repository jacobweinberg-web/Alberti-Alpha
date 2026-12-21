# Repeatable tipping test

Does a loose block tip within one second when its centre starts just inside
or outside the edge of a support? This test compares a recorded release with
the TCAD contact solver at 240 and 480 Hz. It does not measure sliding
friction or verify a complete mechanism.

Two published experiments can be replayed without making the blocks.
[Dry sliding](REPEATS.md) checks resistance on a separate group of wear
tests. [Limestone rocking](ROCKING.md) checks peak angle and timing after
an impact. The [CAD example](GEOMETRY.md) uses dimensions and material
densities to predict a swing. [Variation bounds](VARIATION.md) show when
the outcome depends on the supplied tolerances. The overhang release below
still needs measured trials.

## Prepare the two blocks

Print the [worksheet](worksheet.md). Use uniform rigid blocks with flat
faces and square edges. The nominal free base measures 60 by 60 by 40 mm
and weighs 388.8 g. The loose load measures 30 by 30 by 20 mm and weighs
48.6 g. Both nominal densities correspond to 2.70 g/cm3. Keep the base
unclamped on a level table. Keep all contact faces clean and dry.

Measure width along the direction of overhang, depth front to back and
height vertically. Record actual dimensions and masses. The solver uses
those numbers, assumes centred mass, sharp edges and friction 0.5.
Surface notes document the setup and do not adjust the friction model.

Copy [template.json](template.json) outside the checkout for each session.
Set `session` to a unique dated ID, `source` to `"measured"` for real
releases or `"synthetic"` for practice. Fill both block records, including
surface finish and edge condition. In `table` record surface and level
reading. In `instruments` record measurement resolutions and camera frame
rate. Keep the worksheet, original clips, model revision and JSON together.

## Run the 12 releases

1. Aim a fixed camera perpendicular to the side showing the overhang.
   Include a horizontal reference and the whole fall. Use at least 60 fps
   if available. Mark the load's upper edge so its orientation stays clear.
2. Align the blocks front to back with parallel edges. Set the overhang
   past the right edge to half the measured load width plus the target
   offset. For a 30 mm load, +1 mm means 16 mm overhang. Measure the
   actual overhang before release and enter it as `overhang_mm`. Use a
   placement tolerance of 0.25 mm and a measuring tool fine enough to
   distinguish it. Reset before release if outside tolerance.
3. Release from rest without pushing. Track the maximum tilt of the
   original top face from horizontal during the first second, starting
   at release. Record degrees in `peak_deg` and the video ID in `clip`.
   A peak of at least 20 degrees counts as tipped. Leave the peak null
   if the view or resolution makes the outcome uncertain.
4. Reset both blocks before every release. Keep the specified order
   and retain all attempts, including misses. Document invalid releases
   and replacements on the worksheet. Freeze the model after the first
   six baseline trials before inspecting the six held-out trials.
   The checker reports the two groups separately. Blinding is manual.

## Compare the observations

From the repository root in PowerShell, substitute your session path.

```powershell
Get-Content -Raw -Encoding utf8 C:\bench\run01.json |
  vp exec node packages/workbench-viewer/src/tipping.ts |
  Set-Content -Encoding utf8 C:\bench\run01-report.json
$LASTEXITCODE
```

Each row contains the predicted peak and tipping decision at both rates.
A null match means the peak is missing or the two rates disagree. Check
`baseline` and `held_out` separately. Missing and disputed counts can
overlap. Exit 0 means all 12 classifications agree. Exit 1 indicates
a mismatch, solver disagreement or invalid input. Invalid input prints
an error instead of a report. Exit 2 indicates missing observations
without any disagreements. Only the full session format checks completeness.

For the measured classification gate, add a top-level `uncertainty` object
before inspecting held-out results. Supply positive absolute bounds
`offset_mm` and `peak_deg` covering every release and a nonempty `basis`
describing how you established them. Include overhang error, half the
load-width error and alignment error in the offset bound. Include tracking,
reference and sampling error in the angle bound. No defaults are inferred.

Append `--require-measured` after `tipping.ts` in the command above.
Exit 0 requires `classification_evidence.accepted`. All twelve rows must
have distinct clip IDs and a measured source. The full offset interval must
stay within the placement tolerance. At both rates, the nominal offset and
both endpoints must match the observed decision, and the peak interval
must fall entirely on one side of the 20 degree decision boundary
(20 counts as tipped). Otherwise an agreeing nominal run exits 2.
Synthetic sessions can exercise the same checks but cannot qualify.

`peak_error_deg` reports predicted minus observed tilt at each rate.
Endpoint sampling cannot rule out a reversal inside the interval. The
gate covers only these classification trials with the supplied fixture.
Clip authenticity, model freeze and independent measurement remain manual.

Agreement on tipping does not establish that the peak angles agree.
Report all mismatches and measurement uncertainty before changing any
solver settings. A subsequent tuning pass needs fresh held-out releases.

## Sliding friction bench

From the repository root with the viewer installed, use the original
`COF_measurements_pin_on_disk.zip` from [Jebali, Gennesseaux and Kane](https://zenodo.org/records/14959103)
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)). The report
contains derived fits and prediction errors for all 12 measured traces.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_friction.py .\COF_measurements_pin_on_disk.zip --rapier
```

Each run fits a separate sliding coefficient over seconds 5 through 215
(end excluded). The worker gets only that coefficient and the measured
normal loads from seconds 215 through 425. The measured tangential forces
in this second interval stay in Python for scoring. Omit `--rapier` to
run the direct constant-coefficient calculation alone.

The Rapier bench approximates continuous slip with a 1 kg guided block on
a fixed flat track. It uses the viewer's Rapier build, contact scale and
solver parameters. Both surfaces receive the same fitted coefficient.
Each step imposes 0.2 m/s along the track and leaves normal motion free.
Lost tangential momentum per unit time gives simulated friction force.
Each 100 Hz load sample lasts until its nearest simulation tick boundary.
One trace has 20,999 test samples, treated as evenly spaced like the others.
The comparison includes startup transients. It reports RMS error as a
percentage of mean absolute measured friction force per trace.

On Rapier 0.12.0, the 12 runs spanned 2.30% to 13.47% at 240 Hz and
2.33% to 13.45% at 480 Hz. These are predictions within the same runs.
The assumed speed, mass and geometry isolate sliding contact. They do
not reconstruct the rotating apparatus, simulate changes in lubrication
or establish performance on a different surface. Tipping, breakaway and
independent repetitions require separate measurements.

The second comparison (`other_surfaces`) pools the initial windows of the
other three surfaces under the same contamination protocol. The target surface
contributes no friction values to this fit. The worker still receives its
measured normal loads. These 12 comparisons reuse the same dataset.

Using other surfaces, relative RMS errors ranged from 2.94% to 39.96% at
240 Hz and 2.96% to 39.95% at 480 Hz. Three cases exceeded 15% at each rate.
The largest miss was greased ES5. A shared contamination label does not
justify using the same coefficient for different surface finishes.

Each `surface` entry identifies the steel disc, rubber counterface, finish
and contamination protocol. The [dataset paper](https://pmc.ncbi.nlm.nih.gov/articles/PMC12159877/)
groups BL5 and GL2 as shot peened and ES3 and ES5 as grooved and shot
peened. Keep the disc ID because these broad classes hide texture differences.
Protocols 1, 2 and 3 use single wetting, periodic wetting and periodic wetting
with grease respectively. The reported sliding range spans seven consecutive
30-second fits inside the training period. It describes observed variation.
Replicate uncertainty and measured static friction remain unknown.

## Simulated breakaway

Select a disc and protocol and supply an assumed static coefficient between
the fitted sliding value and 1. For example, use ES5 under protocol 3 with
an illustrative static coefficient of 0.6.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_friction.py .\COF_measurements_pin_on_disk.zip --breakaway ES5 3 0.6
```

This runs a separate Rapier experiment at 240 and 480 Hz. Under 24 N of
normal force, the block settles for 0.25 s before the horizontal pull
increases by 10 N/s. When speed first exceeds 0.1 mm/s, the bench holds
that pull and changes both colliders to the fitted sliding coefficient.
It allows one tick for the new contact setting to take effect, then uses
50 ms of momentum change to estimate sliding resistance. The experiment
does not model re-sticking. Add `--rapier` to also replay sliding traces.

For that example the assumed threshold is 14.4 N. Simulated onset was
14.46 and 14.44 N respectively, followed by about 6.95 N resistance.
The source only records sliding. A physical pull test with synchronized
force and motion measurements is needed to validate onset. The experiment
leaves production contact settings and build verdicts unchanged.
