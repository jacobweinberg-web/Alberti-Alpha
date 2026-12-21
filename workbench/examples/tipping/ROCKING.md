# Free rocking of limestone blocks

Given a measured turning angle, how accurately does the shared solver predict
the next peak on the other side and the time to reach it? In 50 of 135 tests
the measured opposite peak was larger in magnitude. The nominal simulation predicted
a decrease in every case at both rates. This comparison covers one free swing
on a fixed base. The [overhang test](README.md) needs separate evidence for
its loose block, free support and tipping threshold.

The [side-specific support experiment](#estimating-supports-from-earlier-motion)
reproduces 37 increases and predicts three false overturns. The
[compliance experiment](compliance/README.md) isolates contact duration and energy loss.

## Reproduce

From the repository root with viewer dependencies installed, use the bundled
[peak records](rocking_peaks.csv). No download is needed.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_rocking.py
```

To check the extract, download [RockMasonry1.rar from BED](https://experiments.builtenvdata.eu/datasets/92).
Supply its path on a volume with space for the processed histories. This
option needs `bsdtar` with RAR5 support, available as `tar` on recent Windows.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_rocking.py --archive .\RockMasonry1.rar
```

The [script](compare_rocking.py) checks the SHA-256 of the CSV after line
ending normalization. With `--archive` it also checks the original archive
digest, extracts the processed text files into a temporary directory beside
the archive, regenerates the table and requires an exact match. JSON includes
both digests, `archive_checked`, the solver version and every trial. A zero
exit means the comparison ran. There is no acceptance threshold.

## Results

All 135 swings completed at each rate with Rapier 0.12.0. Errors are predicted
minus observed. The time interval runs from peak to peak.

|   Rate | Mean peak error | RMS peak error | Mean time error | RMS time error |
| -----: | --------------: | -------------: | --------------: | -------------: |
| 240 Hz |         −0.218° |         0.892° |       −45.40 ms |       79.32 ms |
| 480 Hz |         −0.220° |         0.893° |       −45.53 ms |       79.39 ms |

At 480 Hz the largest angle error was −2.567° in `BlockGroup_2_n8` (4.809°
predicted, 7.376° measured). The largest timing error was −342.39 ms in
`BlockGroup_12_n11` (354.17 ms predicted, 696.55 ms measured). Doubling
the rate changed predictions by at most 0.0111° and 2.09 ms. The discrepancy
with the experiment persists at both resolutions.

### Checking the unexpected increases

- The first and third recorded peaks are on the same side. In **all 135**
  tests the third was smaller in magnitude. Asymmetric edge contact and
  geometry can give different amplitudes on opposite sides. The study
  discusses this in sections 5.1 and 5.2. A larger opposite angle alone
  cannot establish an energy gain.
- In 47 of the 50 increases, the last 36 frames (about a quarter second)
  fell entirely after the archive's stop index. Subtracting their median
  angle from both signed peaks left all 47 increases intact. The median
  absolute offset was 0.0053°. The median absolute shift required to
  equalize the magnitudes, the midpoint of the two signed peaks, was
  0.207°. The final orientation is a proxy for rest. Three cases lacked
  enough frames. The simulation and scores use the original angles.
- The release involved a threaded stop. The first peak used here follows
  one zero crossing in 128 records and two in seven, counted from the
  processed start index. The first recorded peak speed reached 0.0283 rad/s
  in magnitude. The model starts at rest. The histories lack a force
  channel to rule out residual forcing or identify its contribution.

## Measurement and model

The archive contains 135 entries across twelve nominal heights from 200 to
750 mm. `BlockGroup_1_n7` and `BlockGroup_1_n13` have identical raw camera
files, leaving 134 distinct histories. We retain all 135 for comparison. The paper reports
120 tests. These results describe the archive, with no assumption that each
record represents a distinct specimen or a blind holdout.

The CSV retains the test directory name, mass and dimensions from columns
0–3 of `Singular_data.txt` and the first three signed x rotations and frame
indices from columns 1–2 of `HalfCycle_and_Impact_data.txt`. We check each
peak against time and rotation in columns 0 and 4 of `TimeHistory_data.txt`
using zero-based indices at 145 frames/s. The table also includes the prior
zero-crossing count, the first peak's x rate from column 16 and the final
median or an empty field. The start and stop indices come from columns 18–19
of `Singular_data.txt`. Each adjacent pair of peaks contains one zero crossing.

The [worker](../../../packages/workbench-viewer/src/rockingBench.ts) gets
only nominal geometry, mass and the magnitude of the first listed peak.
It mirrors negative starts for a symmetric uniform cuboid with sharp edges
and exact cuboid inertia. One edge rests on the rigid horizontal floor.
The [shared solver](../../../packages/workbench-viewer/src/physics.ts) uses
its default zero normal restitution. To approximate the study's static
limestone pair coefficient of 0.70 (Table 1), Rapier averages the floor's
0.50 with a block setting of 0.90. We use this coefficient throughout.
Neither observed energy loss nor fitted side-specific geometry enters the
simulation.

We recover x rotation as `atan2(R32, R33)`, matching column 4 of the
archived histories. The paper's equation 4 uses `atan2(−R23, R33)`.
These agree in planar motion but can differ when other axes turn.
The most negative sample between two zero crossings gives the
opposite peak. The worker stops at the return crossing, a 90° tilt or
three seconds. Overturns and incomplete swings remain in the report and
are counted outside numerical error summaries. The camera frame interval
is 6.90 ms. Individual measurement bounds, edge condition, initial
three-dimensional motion and contact compliance remain unresolved.
This bench leaves `engineering_verification` false.

## Estimating supports from earlier motion

If a particular pair of surfaces is already in motion, can we infer how
each side restores the block toward upright? From the repository root run

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_arms.py --rapier
```

Omit `--rapier` for just the analytical comparisons. Add `--archive .\RockMasonry1.rar`
to check the [arc data](rocking_arcs.csv) against the original archive.
The [extractor](compare_arms.py) stores the raw file hash, counted frames
with missing marker values, scored peak and frame, and three weighted
statistics per arc. Both excerpts use the attribution below.

Each forecast starts from a **known turning point** and uses earlier motion
of that recording. Identifying the turning point itself requires seeing
the direction reverse. This is a retrospective diagnostic. It cannot
forecast the initial release of a new block using its CAD dimensions alone.

- For peaks 1 to 2, use the latest opposite-side arc and the current
  arc through peak 1, starting no earlier than the archive's start index.
- For peaks 3 to 4, use the two complete arcs containing peaks 1 and 2.
  The third peak angle initializes the forecast.
- Determine sides by zero crossings of column 4. Omit four frames from
  each end adjoining a crossing and from the recording start. Keep the
  initial turning point. No later angle, fitted period, measured loss,
  archived energy or measured rate initializes the simulation.

The [planar reference](../../engine/src/alberti_physics/rocking.py) uses
the absolute angle θ on each side. Let h be half the height and K the
nominal central moment per unit mass plus h². With effective horizontal
arm a and a sticking pivot, `(K + a²) θ'' = g (h sin θ − a cos θ)`.
Average this equation over the arc with squared sine weights that vanish
at its ends. Take centered second differences at 145 Hz. Solve the
resulting quadratic for the unique arm inside one nominal block width.
These arms can exceed the nominal half-width. They can absorb effects of
contact deformation, tilt or errors in inertia. They are not measurements
of where the stone touched.

At impact, conservation of angular momentum about the incoming support
gives a retained kinetic energy fraction of `(K − ab)² / ((K + a²)(K + b²))`
for the change from arm a to b. A shorter opposite arm can then give a
larger angle while losing energy. The separate Rapier experiment gives
the contact proxy span a + b and places the mass centre a from its first
edge. Nominal inertia and mass remain unchanged. No prescribed energy
loss or later observation enters the solver.

| Swing and model       | Returns | Larger peaks captured | False increases | Paired peak RMS, nominal → fitted | Paired timing RMS, nominal → fitted |
| --------------------- | ------: | --------------------: | --------------: | --------------------------------: | ----------------------------------: |
| 1 to 2, analytical    | 130/135 |                 40/50 |              14 |                   0.864° → 0.512° |                    72.78 → 47.66 ms |
| 1 to 2, Rapier 240 Hz | 132/135 |                 37/50 |              10 |                   0.897° → 0.583° |                    79.75 → 56.01 ms |
| 1 to 2, Rapier 480 Hz | 132/135 |                 37/50 |              10 |                   0.898° → 0.584° |                    79.83 → 55.52 ms |
| 3 to 4, Rapier 240 Hz | 135/135 |                 34/45 |              17 |                   0.585° → 0.378° |                    51.68 → 26.72 ms |

Each error comparison uses only rows where both models returned. Every
physical recording returned. The nominal models returned in all cases.
Both Rapier rates incorrectly overturned `BlockGroup_10_n5`, `BlockGroup_10_n6`
and `BlockGroup_7_n3` with inferred arms. Excluding the duplicate and nine
records with a marker gap through the target leaves 125. At 240 Hz,
123 returned on the first swing and their RMS angle error fell from
0.906° to 0.562°. Two false overturns remain.

For the first swing, averaging both arms in the analytical model recovers
zero increases. Swapping them recovers one and loses 30 returns. Using
the median arms from other records of the same nominal height recovers 28
but loses 10 returns and worsens timing RMS from 76.96 to 87.92 ms. Donors
are aligned by rotation sign, with duplicate raw files counted once and
the target history excluded. The archive cannot identify independent
specimens for this comparison. Do not assign these estimates to a new design.

## Attribution

The CSV is an excerpt with renamed fields and derived diagnostics from
[Lourenço, Colombo, Vlachakis, Giouvanidis, Savalle and Mendes (2026), version 1](https://doi.org/10.60756/uminho-jh25),
under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
[Colombo et al. (2025)](https://link.springer.com/article/10.1007/s10518-025-02224-8)
describe the original experiment. The Built Environment Data Experiments
service is described by [Shahnazaryan et al. (2024)](https://doi.org/10.1002/eqe.4231).
