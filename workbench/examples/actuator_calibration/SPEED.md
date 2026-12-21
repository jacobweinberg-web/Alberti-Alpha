# Checking shaft speed against other measurements

**Keep the published conversion provisional.** A separate current sensor
supports the one-count-per-cycle interpretation in 22 of 24 unloaded steps.
The same check works poorly in reverse. The [100 kHz discrepancy](../pulley_lift/README.md#encoder-check)
remains open. This workbook has no second speed sensor, independent clock,
or record of payload height.

For recordings with two pulse streams, see [paired shaft measurements](#paired-shaft-measurements).

## Reproduce the comparison

Download the [original ZIP](https://data.mendeley.com/public-api/zip/2rkpsss6fd/download/2)
and extract `MotorsData_rev.xlsx`. From the repository root run

```powershell
uv run --project workbench/engine --frozen python workbench/examples/actuator_calibration/check_speed.py .\MotorsData_rev.xlsx
```

The script checks the workbook SHA-256, then prints JSON with every window,
including misses. IDs start with the workbook header cell. Square-wave IDs
add the start timestamp in microseconds. The derived frequencies, trial means
and comparisons use [dos Reis, Couto and Morandin Junior, version 2](https://doi.org/10.17632/2rkpsss6fd.2)
under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).

## Does the current fluctuate at the expected frequency?

[Brush commutation can modulate current](https://www.ti.com/document-viewer/lit/html/SSZT357).
We explored the unloaded steps and chose a simple hypothesis that the current
contains components at one and two cycles per motor turn. Their physical
origin and harmonic orders are unconfirmed. The search uses only the
`Current` column and timestamps. It never uses encoder data to pick a peak.

For every full-duty `StepNoLoad` trial, take all 201 samples from 0.50 s on.
Remove a straight trend and compute the squared Fourier amplitude, padding
to 8,192 points. Choose the frequency `f` between zero and half the sample
rate that maximizes power at `f` plus power at `2f`. Use the average sample
rate `fs` from elapsed time and assume uniform sampling. Frequencies above
half that rate [fold into the sampled band](https://www.analog.com/en/resources/design-notes/foldedfrequency-calculator.html).

Separately, divide the absolute count change by elapsed time, 1,800 pulses
per motor turn and the proposed counts per pulse. Compare the resulting
rotor frequency, folded into the same band, with the current peak. A match
means a difference within one unpadded Fourier bin (`fs / sample count`).
Padding only refines the search grid.

| No-load windows                 | Windows | Matches ×1 | Matches ×2 | Matches ×4 | Median ×1 difference (Hz) |
| ------------------------------- | ------: | ---------: | ---------: | ---------: | ------------------------: |
| A step                          |      10 |         10 |          0 |          0 |                     0.024 |
| B step                          |      14 |         12 |          0 |          0 |                     0.014 |
| A square wave, clockwise        |      30 |         30 |          0 |          0 |                     0.050 |
| B square wave, clockwise        |      30 |         13 |          6 |          6 |                     3.342 |
| A square wave, counterclockwise |      20 |          0 |          0 |          0 |                     6.691 |
| B square wave, counterclockwise |      20 |          1 |          0 |          0 |                    14.112 |

The separate `SquareWave` trials test the same search without retuning.
Take every full-duty segment and skip its first 0.50 s. Each of the 20
trials contributes five windows. They share a trial history and have
coarser resolution, about 2 Hz versus 0.50 Hz for the steps. Matches for
different count modes can overlap.

At the nominal 470 rpm output and 17:1 reduction, the rotor turns about
133 times per second. If its frequency is `fs + f`, output speed is
`60 * (fs + f) / 17` rpm. That interpretation misses motor B steps FN254
and FN1013 by 51.07 and 52.76 rpm. Other aliases and harmonics can give
the same sampled frequency. The shared clock also hides common timing
errors. The comparison cannot establish absolute speed.

## Do the lift voltages and currents support a different count mode?

Use the 75 readings in [0.50, 1.25) s of each full-duty `StepLoaded` trial.
For a [constant-flux DC motor at steady speed](https://www.engr.siu.edu/staff/spezia/Web438A/Lecture%20Notes/lesson14et438a.pdf#page=3),
back EMF is proportional to speed. With terminal voltage `V`, current `I`
and winding resistance `R`, compare the lift to the same motor's unloaded
step averages `V0` and `I0`.

```text
lift rpm = unloaded rpm * (V - R * I) / (V0 - R * I0)
```

The electrical range uses no encoder values. Its assumptions are

- Allow 470 rpm ±10% at the measured no-load voltage (11.93 or 11.96 V).
  [Table 3 of the experiment](https://pmc.ncbi.nlm.nih.gov/articles/PMC8752902/#tbl0003)
  gives 470 rpm at 12 V. The [XYT catalogue](https://www.xytmotors.com/web/index.php?classid=52&id=157&lanstr=zh_cn&topclassid=16)
  gives ±10% for the A58-555-1280 at 17:1. This is a sensitivity assumption.
  The catalogue current ratings differ and the exact supplier is unknown.
- Assume a forward start from zero current, nonnegative back EMF and terminal
  voltage below the driver's 16 V maximum in Table 3. Under
  `L dI/dt = V - R I - back EMF`, current cannot rise above `16 / R`.
  The largest unloaded start readings of 14.79 and 16.31 A then give
  upper limits of 1.082 and 0.981 ohm. Evaluate the speed ratio at zero and
  that upper limit. It is monotone with a positive denominator here.
- Assume the same resistance and flux across runs, negligible mean inductive
  voltage after startup, no extra brush drop and accurate electrical readings.

The ×1 speeds fall inside all 92 conditional ranges. Dividing them by two
or four falls below every range. For example, motor A at LA1 gives
380.14–513.57 rpm from the electrical model and 462.62 rpm from counts.
The ranges are 120–322 rpm wide. The closest ×2 miss is just 4.58 rpm
at A MN1422. Moreover, 22 lift means exceed even the paper's listed
5 A stall current. Treat the ratings and sensor calibration as unresolved.

Neither check establishes a correction factor or validates partial-duty
operation. Measure the geared shaft directly with a synchronized tachometer
and record payload motion separately before using the lifts for accuracy claims.

## Paired shaft measurements

This separate experiment uses the `Tacho` and `Ecn In` channels of
[Ignacio Gutierrez's gearbox recordings, version 1](https://doi.org/10.17632/whj3wxhw8j.1).
The [derived counts](gearbox.json) are distributed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
They test our comparison procedure on another rig. They cannot calibrate
the lift motors above.

From the repository root use a fresh output filename. The example deliberately
retains the frequency warnings, so the second command exits 1.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/actuator_calibration/compare_gearbox.py --out counts.json
uv run --project workbench/engine --frozen tcad physics calibrate speed-check counts.json
```

To regenerate the counts, download the [original ZIP](https://data.mendeley.com/public-api/zip/whj3wxhw8j/download/1)
and run `extract_gearbox.py <zip> --out <new-file>`. It checks the archive
digest. We count rising crossings of 2.5 V on the tachometer and 0 V on
the input encoder. The clock resets every 8,192 samples. We assume
continuous blocks at 20,480 Hz. The output encoder's shaft location is
uncertain so it is excluded from scoring.

In `Nextmon_GPS_3` every one of 244 complete tachometer intervals contains
360 input counts. We assume one tachometer pulse per revolution, consistent
with nominal 1,500 rpm. This infers the scale. We reserve files 1, 2 and 4.
The exploratory tolerance is 15 rpm, 1% of nominal, with one sample of
clock uncertainty. Differences are encoder minus tachometer.

| File | 10 s difference | Upper absolute error from counts and clock | Fastest half-second encoder rate | Complete tachometer periods | Excess encoder counts across complete periods |
| ---- | --------------: | -----------------------------------------: | -------------------------------: | --------------------------: | --------------------------------------------: |
| 1    |       −2.63 rpm |                                   8.65 rpm |                         8,168 Hz |                         200 |                                            +7 |
| 2    |       −2.67 rpm |                                   8.68 rpm |                         8,886 Hz |                         241 |                                            +1 |
| 4    |       −4.75 rpm |                                  10.77 rpm |                         8,030 Hz |                         188 |                                            +3 |

The tachometer resolves only 120 rpm per count in half a second. All 60
short windows are inconclusive, and 24 also flag possible operation above
the header's 8,000 Hz frequency limit. All three 10 s averages lie inside
the tolerance after quantization, but each includes flagged intervals.
The limit is a screening threshold. The records cannot establish how many
pulses, if any, went undetected.

As a separate diagnostic, count encoder edges from the first tachometer
edge up to, but excluding, the last. This removes partial tachometer turns.
The excess counts above correspond to differences of +0.117, +0.017 and
+0.050 rpm. Totals held when shifting the encoder threshold by ±0.5 V.
This uses the same recording and clock. It leaves the range warnings intact.

## Using your own counts

Use the generated `counts.json` as a template. Identify two distinct
instruments, specify whether data are synthetic and whether either scale
was inferred, and supply synchronized windows of unidirectional motion.
Use one window ID per observation. Report decoded counts and the underlying
pulses per sensor revolution. For example, with a rotor encoder ahead of a
17:1 gearbox set `turns_per_output_rev` to 17 and use 1 for a tachometer
on the output. Set `counts_per_pulse` to 1, 2 or 4 for the actual decoder.
The optional frequency limit and window peak rates refer to pulse cycles
per second before decoding.

The comparison allows one boundary count either way per channel, clips
counts at zero and applies the common time uncertainty to the difference
in turns. It reports `within` only when the upper error bound meets the
tolerance, `outside` when the lower bound exceeds it and `unresolved` in
between. A frequency limit can flag an observed peak or a possible excess
based on the average. Supply peaks when available because averages hide
bursts. Zero motion also flags a window. Exit 0 requires every window
within tolerance and free of flags. Exit 1 retains questionable results.
Exit 2 indicates invalid input. No outcome proves absolute calibration.
