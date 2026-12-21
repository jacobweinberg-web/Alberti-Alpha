# Measuring friction and edge compliance

Use `tcad_contact_calibrate` to estimate contact coefficients and check
force predictions on reserved runs. The [example](p0.json) uses three
fresh locations on one rubber specimen. The first two give an effective
normal stiffness of **221 N/mm**, a peak resistance ratio of **1.318**
and a sliding coefficient of **1.157**. No impact damping was identified.
The coefficients describe this pin, support and test protocol.

From the repository root, run the bundled measurements offline.

```powershell
uv run --project workbench/engine --frozen tcad tools describe tcad_contact_calibrate
uv run --project workbench/engine --frozen tcad tools call tcad_contact_calibrate --input workbench/examples/tipping/contact/p0.json
```

The same data-only tool is available through `tcad tools serve`. A completed
call returns estimates, fit ranges, provenance, a digest of the normalized
measurements and per-trace errors. Bias is predicted minus measured force.
RMS and maximum absolute errors are in newtons. There is no acceptance
threshold. `engineering_verification` stays false and solver defaults and
build verdicts stay unchanged.

## What to measure on a real edge

1. Fixture one edge against the intended floor. Record its radius, loaded
   length, material, backing, orientation, wear, temperature, sensor range
   and sampling clock. Test the opposite edge separately if it differs.
   Measure machine deflection with a rigid reference in both directions.
2. Zero the sensors and record unloaded approach, first touch, loading,
   unloading and separation. Synchronize local displacement with force.
   Alternatively subtract the independently measured fixture deflection.
   If the starting position is already compressed, record the preload.
   Use several closing and opening speeds covering those in the release.
3. At several measured normal loads, record the tangential force at first
   slip and steady sliding in both directions. Distinguish local slip from
   motion of a flexible test rig. Record a combined loading and sliding run
   to check how normal-force errors affect friction.
4. Reserve entire runs before fitting. Keep all channels from a location
   together. Repeat on another specimen to check transfer. Finally record
   an independent free release with angle, horizontal travel, contact
   timing and edge compression to test the [trajectory](../GEOMETRY.md#sliding-and-dynamic-edge-compression).
   Force prediction with prescribed motion alone cannot establish that trajectory.

## Input and interpretation

Each `alberti.contact/1` file describes one interface and one set of
conditions. Set `source.synthetic` truthfully and include the instrument,
date and source. Give every trace a unique `id`, a `role` of `fit` or
`held_out` and a common `run_id` for channels from the same physical run.
When omitted, `run_id` defaults to `id`. Each measured channel needs both
roles. Only fit samples enter the estimates, with equal weight per sample.
Longer or more densely sampled runs therefore count more.

| Trace kind    | Measurements                              | Interpretation                                                                                                                       |
| ------------- | ----------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------ |
| `compression` | `indentation_mm`, `rate_mm_s`, `normal_n` | Signed travel from the datum and closing speed, both positive inward. Load is absolute. Optional trace `preload_n` defaults to zero. |
| `sliding`     | `speed_mm_s`, `normal_n`, `tangent_n`     | Signed relative slip and signed force on the moving body. Resistance opposes motion.                                                 |
| `paired`      | All five simultaneous values              | `tangent_given_normal` uses measured load. `tangent` uses the predicted load.                                                        |
| `breakaway`   | `normal_n`, `threshold_n`                 | Positive normal load and magnitude of resistance at onset.                                                                           |

The [fit](../../../engine/src/alberti_physics/contact_calibration.py) converts
lengths and velocities to SI and scores the [rocking force laws](../../../engine/src/alberti_physics/dynamic_rocking.py).

- For `normal_model: "kelvin_voigt"`, the default, the spring demand is
  `E = preload + k d`. A gap (`E < 0`) carries no load. Otherwise
  `N = max(0, E + c u)`. Fit nonnegative stiffness and damping on loaded
  samples with separate displacement and rate information. At least three
  loaded points and positive stiffness are required. Zero load constrains an
  inequality, so those points enter scoring only. Check `open_gap_conflicts`
  for measured loads across predicted gaps. Compare against the separately
  fitted spring-only errors. A well-conditioned fit alone cannot identify
  the physical origin of hysteresis.
- Use `normal_model: "spring"` for an incremental stiffness estimate only.
  Rate is optional. A missing damping coefficient remains unknown.
- Sliding force is `−μ N tanh(v / v*)`. Set `friction_speed_m_s` (`v*`)
  before fitting and retain it in simulation. The tool fits one coefficient
  at this fixed scale and reports moving, loaded sample counts. A narrow
  range of speeds cannot identify the transition near rest. Breakaway
  fits a separate `threshold = static_friction × N` relation.

When the fit includes zero-preload compression, damping and sliding,
`dynamic_edge` contains just the three values accepted by one edge of
`tcad_rocking.dynamic`. Review the errors, test range and contact geometry
before copying it into `negative_edge` or `positive_edge`. The two edges
must share the simulation's speed scale. The separate `static_friction`
input is for the sticking check. Never splice friction and damping from
unrelated fixtures into a claimed measured edge.

## Rubber results and reproduction

Michal Zurek, David Rebenda, Martin Vrbka and Martin Hartl published the
[grip measurements](https://doi.org/10.5281/zenodo.22671100) under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
The [preprint](https://doi.org/10.21203/rs.3.rs-11163671/v1) describes the
smooth spherical polyester pin of radius 20 mm and the P0 rubber bonded to
PMMA. [rubber.py](rubber.py) checks the SHA-256 of each original CSV
(2.1.01, 2.2.01 and 2.2.02) and derives the compact averages and peak
proxies in `p0.json`. To repeat the extraction, supply `DATA_Zenodo.zip`
from that deposit. The script also rotates the reserved location.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/contact/rubber.py C:\bench\DATA_Zenodo.zip --out "$env:TEMP/p0.json"
```

Each row below uses the other two locations for fitting. All errors are in N.

| Reserved location | Fitted k (N/mm) | Normal RMS | Raw machine travel RMS | Peak absolute error | Sliding RMS |
| ----------------- | --------------: | ---------: | ---------------------: | ------------------: | ----------: |
| 1                 |           232.0 |       3.61 |                   1.07 |                0.35 |        1.69 |
| 2                 |           209.0 |       3.84 |                   1.22 |                0.41 |        0.13 |
| 3 (bundled split) |           221.2 |       0.87 |                   0.26 |                0.06 |        1.73 |

- **Compression.** Linear regressions with intercepts on rigid-steel
  loading ramps give rig compliance of 0.010271 mm/N vertically (10–50 N)
  and 0.003353 mm/N laterally (10–85 N). Average the 10–50 N loading ramp
  in ten consecutive groups of nearly equal size. Use the first as the
  preload datum and score the remaining nine. Correct indentation by
  subtracting `Cz ΔF` from recorded travel. Rates are gradients of the
  averaged corrected positions. Force selects the windows and enters this
  correction. The machine-travel column expresses the same test as a
  series spring using `ΔF = ΔZ / (Cz + 1/k)` in consistent units. Its
  smaller error follows algebraically from the added rig compliance.
- **Peak.** During lateral travel at nominal 1 mm/s under 50 N, trim at
  15 s to exclude deceleration and unloading. Use the maximum of
  `|Fx| / Fz` smoothed with a 31-point quadratic Savitzky–Golay filter,
  excluding the 15 endpoints on each side. Multiply by the corresponding
  normal force. The ratio is a proxy for breakaway. The smallest error is
  close to the 0.05 N sensor resolution. The test lacks local slip tracking.
- **Sliding.** Use eight fixed 1 mm windows from 6 to 14 mm of corrected
  travel. Average the two forces and fit travel against time in each window.
  This choice avoids using other locations to select a steady region.
  The error describes window means. The paper uses a steady-region median.
  The chosen regularization speed of 0.1 mm/s keeps the measured motion
  near the sliding limit. We selected this numerical scale before the fit.

For additional experiments see the [preloaded heel and forefoot cycles](MAJOR.md)
and [dry polymer on steel](../REPEATS.md#export-the-eight-run-means-for-contact-calibration).
These tests cover different interfaces. None measured the weighted CAD
block or the [limestone releases](../ROCKING.md).
