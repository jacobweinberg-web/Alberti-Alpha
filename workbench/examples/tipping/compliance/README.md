# Does finite contact duration explain the rocking errors?

No tested symmetric foundation predicted any of the **50 larger opposite
peaks** in the [limestone recordings](../ROCKING.md). Allowing normal
deformation reduced mean timing bias, yet increased both timing and angle
RMS errors. These comparisons leave the production solver unchanged.

## Full camera histories

**Long releases remain unreliable.** On the 450 mm block the camera recorded
99 upright passages. All four contact settings predicted between 21 and 26.
One 200 mm run matched the count of 19 at ordinary tolerance and fell to 10
on refinement. Neither a first peak nor a small energy residual establishes
long-term accuracy.

With the [BED 92 archive](https://experiments.builtenvdata.eu/datasets/92)
run this separate [trajectory comparison](trajectory.py) from the repository root.
It verifies the archive digest before extracting the nine required tables.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compliance/trajectory.py .\RockMasonry1.rar --workers 4
```

The first numbered record from groups 1, 6 and 12 covers a short, medium
and tall block. These three records have complete markers over 5,249 frames.
Each starts from rest at the first listed turning angle and runs to the
archive's stop time at 145 frames/s. The initial push is outside the window.
The solver never restarts at a crossing, estimates supports from later
motion or adjusts the clock to align peaks. The same four fixed settings
as the single-swing study use measured interface stiffnesses at two pressures
and substitute static friction for sliding. Damping remains a sensitivity
parameter. No parameter was fitted to the scored histories.

Ranges cover all four settings and both integration tolerances.

| Record | Duration | Upright passages measured | Predicted |  Angle RMS | First passage error |
| ------ | -------: | ------------------------: | --------: | ---------: | ------------------: |
| 1 n1   |   3.06 s |                        19 |     10–19 | 2.40–4.70° |     −2.2 to −1.4 ms |
| 6 n1   |  16.81 s |                        99 |     21–26 | 3.37–3.91° |   −65.0 to −57.9 ms |
| 12 n1  |  16.30 s |                        69 |     30–32 | 1.24–1.28° |   +27.3 to +31.2 ms |

Tightening tolerance from 10⁻⁷ to 10⁻⁸ changed passage counts in four
of twelve pairs. For 1 n1 at 100 MPa/mm and 1% damping, further checks
at 10⁻⁹ and 10⁻¹⁰ yielded 14 and 12. The report flags unstable counts
and incomplete pairs. Matching counts still allow phase and amplitude error.

- Rotation is the signed camera angle. Passage time is interpolated at
  zero tilt, which cannot resolve first contact or impulse duration.
- Translation compares horizontal and vertical displacement of the simulated
  center of mass with the four-marker centroid, relative to their initial
  positions. The unknown offset matters during rotation. Horizontal drift
  between the first and third upright passages cancels a fixed offset
  in planar motion.
- The energy comparison uses finite differences of position and angle on the same
  camera clock to estimate kinetic and gravitational energy change for both paths.
  It omits spring storage and out-of-plane motion. The independent solver
  balance includes spring storage and integrated dissipation. Neither
  measures contact work directly.

## Reproduce

From the repository root, run the [comparison](compare.py) with the bundled
[peak data](../rocking_peaks.csv). Omit `--refine` for the ordinary run and
`--workers` for a single process. No viewer, network or archive is needed.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compliance/compare.py --workers 4 --refine
```

The command prints JSON with every trial and keeps failures outside numerical
scores. The original comparison and this one use all 135 archive rows.
`BlockGroup_1_n7` and `BlockGroup_1_n13` duplicate a history. The 134 distinct
histories include repeated tests. We used the first turning angle and nominal
geometry and mass, assumed rest and mirrored negative starts. Timing runs
between consecutive opposite extrema using the camera's 145 frames/s.
No measured second peak or elapsed time enters a simulation or sets a parameter.

Add `--arms` for a separate interaction diagnostic. It uses the same
[earlier motion](../ROCKING.md#estimating-supports-from-earlier-motion) as the asymmetric rigid calculation.
If the inferred distances are a on the starting side and b on the opposite
side, the foundation spans [−a, b] under the nominal centre of mass. Its
midpoint offset `(b − a)/2` changes compression, compression rate and
the lever for the pressure resultant. Mass and central inertia retain
their nominal values. The full area used for damping scales with the span.
The rigid comparison uses [free_swing](../../../engine/src/alberti_physics/rocking.py).
These supports are hypothetical. An arm inferred from measured acceleration
may already include deflection and distributed contact, so applying both
corrections could count the same effect twice.

## Asymmetric support diagnostic

On all 135 starts the rigid asymmetric model predicted 130 returns. None of
the four compliant settings recovered the five missing returns. Every
setting also overturned `BlockGroup_7_n8` and `BlockGroup_9_n7`, leaving
128 common returns. All seven histories actually returned.

| Same 128 returns | Peak RMS | Time RMS |
| ---------------- | -------: | -------: |
| Asymmetric rigid |   0.505° | 43.15 ms |
| 15 MPa/mm, 1%    |   0.703° | 91.58 ms |
| 15 MPa/mm, 10%   |   0.627° | 86.50 ms |
| 100 MPa/mm, 1%   |   0.651° | 64.37 ms |
| 100 MPa/mm, 10%  |   0.586° | 61.05 ms |

Mean angle bias was +0.41° to +0.52° with distributed contact. Tightening
tolerances tenfold changed no outcomes and moved peak times by less than
0.022 ms and angles by less than 0.000081°. These results argue against
using the inferred dynamic arms directly as physical patch boundaries.
They cannot isolate the cause of the missed returns.

## Symmetric predictions

Errors are predicted minus observed. Every case completed on all 135 rows.
The analytical rigid control below uses instantaneous plastic contact.
[Rapier](../ROCKING.md) is a separate reference.

| Normal stiffness (MPa/mm) | Damping sensitivity | Peak RMS | Time RMS | Time bias | Median transfer | Max indentation |
| ------------------------- | ------------------- | -------: | -------: | --------: | --------------: | --------------: |
| Rigid                     | —                   |   0.875° | 78.13 ms | −34.47 ms |               0 |               0 |
| 15                        | 1%                  |   1.060° | 94.18 ms | +11.15 ms |        0.340 ms |        0.132 mm |
| 15                        | 10%                 |   0.990° | 89.55 ms |  +5.70 ms |        0.290 ms |        0.090 mm |
| 100                       | 1%                  |   1.021° | 86.86 ms |  −0.05 ms |        0.114 ms |        0.069 mm |
| 100                       | 10%                 |   0.964° | 83.60 ms |  −4.94 ms |        0.093 ms |        0.046 mm |

Transfer is the interval from first compression of the new edge to final
release of the old edge, using linear interpolation of depth between
accepted steps. A negative value would indicate a gap. The interval may
include intermittent contact. The largest transfer was below 0.62 ms.
One camera frame spans 6.90 ms, so the experiment cannot resolve these
predicted intervals. Maximum indentation includes both edges and the entire
swing, sampled at accepted steps.

## How the calculation works

The rigid control integrates the exact nonlinear gravitational arcs by
quadrature with a square-root substitution at each turning point. Conservation
of angular momentum about the new corner gives the speed multiplier
`1 − 1.5 sin²(α)` for a homogeneous rectangular block with tipping angle
`α = atan(width / height)`. Squaring that multiplier gives the fraction of
kinetic energy retained at impact.

The [compliant calculation](../../../engine/src/alberti_physics/compliance.py)
allows vertical and horizontal translation and rotation about the centre of
mass. At release the contact strip supports the weight. A linear depth
profile along the base gives a triangular initial pressure. Local pressure
is zero for open contact. Positive compression δ gives pressure
`k δ + c max(dδ/dt, 0)`. We integrate this pressure and its first moment
exactly over the compressed strip, applying damping only on its closing
portion. The active area can shrink, grow or vanish. There is no additional
impact impulse.

[Table 1 of Colombo et al.](https://link.springer.com/article/10.1007/s10518-025-02224-8/tables/1)
gives interface stiffnesses of 15 and 100 MPa/mm at pressures of 0.1 and
1 MPa respectively. Each sensitivity holds one stiffness fixed
(1 MPa/mm = 10⁹ N/m³). Local elastic pressure can reach 6.92 MPa in the
stiffer simulations. Extrapolating a single stiffness outside its measured
stress level is an approximation. For shear we apply the published static
coefficient 0.70 to the normal resultant N using the regularized force
`−0.70 N tanh(v / 0.0001)` with floor-plane slip speed v in m/s.
This admits creep and omits tangential elasticity.

[Vlachakis et al., sections 4.1–4.2](https://www.sciencedirect.com/science/article/pii/S0950061823005925)
report about 1% vibration damping and 7.2–12% equivalent damping from
combined plastic and frictional hysteresis. Our 1% and 10% cases explore
these scales. Neither is a measured impact parameter. For block mass m
and full area A, `c = 4 ζ √(m k / A)` matches the cycle loss of a linear
oscillator at damping ratio ζ under small full-face harmonic compression.
The closing-only dashpot acts over half a cycle. Actual rocking changes
the contact area and the effective mass.

## Independent checks and limits for the symmetric study

Mechanical energy includes translation, spin, gravity relative to the
undeformed level position and spring storage. We integrate normal damping
power and frictional heating separately. At the opposite turn the sum
of remaining energy and these losses matched initial energy to within
1.3 × 10⁻⁶ relatively. LSODA used relative tolerance 10⁻⁷ and component
absolute tolerances scaled in SI. Tightening both tenfold changed peak
magnitudes by less than 0.000092° and durations by less than 0.018 ms.
The refined relative energy residual stayed below 2.1 × 10⁻⁷. The
[tests](../../../engine/tests/test_compliance.py) check local traction
by quadrature, gravitational similarity and zero-loss motion.

These checks concern numerical consistency. Contact forces and material
deformation were not measured in these records. Stress dependence,
damage, asymmetry, residual forcing and three-dimensional motion remain
possible contributors. See [BED 92 and attribution](../ROCKING.md#attribution)
for the original study and the licensed data excerpt.
