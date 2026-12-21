# Sliding force on a separate group of dry wear tests

The fit predicted 4.9285 N and overestimated the mean friction force in all
four reserved tests. The largest relative RMS error was 6.14% on test 555695.
This comparison covers one surface pair under one nominal load and speed.
It leaves production contact settings and build verdicts unchanged.

## Reproduce

From the repository root, run the comparison on the [compact data](repeats.json).
Omit `--rapier` for a Python-only calculation with no viewer dependency.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_repeats.py --rapier
```

To recompute the same report from the [original ZIP](https://data.mendeley.com/public-api/zip/nbz7hs4ckn/download/1),
save it as `runs.zip` outside the checkout and pass its path.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_repeats.py --archive C:\bench\runs.zip --rapier
```

Andreas Gebhard and Marc Fickert published the [block-on-ring data, version 1](https://data.mendeley.com/datasets/nbz7hs4ckn/1)
under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
The [script](compare_repeats.py) verifies the ZIP SHA-256 before reading its
members in memory. Both paths check the same SHA-256 of the parsed summaries.
The report includes both hashes. A successful run means the comparison ran.
There is no engineering acceptance threshold.

## Export the eight run means for contact calibration

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_repeats.py --contact-out "$env:TEMP/peek.json"
```

Pass the JSON object in `peek.json` as the input to `tcad_contact_calibrate`.
The export keeps the same four fit runs and four held-out runs. Each
`sliding` trial has one measured mean from Gebhard and Fickert's corrected
force channel. The file credits the authors and records the source DOI,
[CC BY 4.0 license](https://creativecommons.org/licenses/by/4.0/) and
changes. The ordinary comparison report still prints to standard output.

The export uses a nominal +1,000 mm/s slip speed and 16 N normal force.
Resistance opposes sliding, so `tangent_n` is the negative of the positive
mean shown below. The fit gives the same sliding coefficient, 0.308029.
Signed force bias in `tangent_given_normal` therefore has the opposite
sign to the direct resistance bias. Each trial's RMS error equals the
absolute error of its single mean. For test 555696 that is 0.0326 N.
The 0.0468 N signal RMS in the comparison includes variation across all
10,800 readings. Averaging removes that variation.

## Split and measurement

The dry pair was Victrex PEEK FG340 against ground AISI 52000 steel
(reported Ra 0.14–0.19 µm). The tests used nominal 1 m/s sliding and 1 MPa
over 16 mm², giving 16 N nominal normal force. There is no independent
normal-force trace. The separate test IDs fall into two groups. Within each
group the recorded ambient temperature, humidity and sliding speed are
identical at every selected sample. Keep each group together and count one
held-out group. The data do not establish four independent test sessions.

Use the zero-based columns in each accompanying YAML header. Round elapsed
seconds (12) to the nearest second and take 10,800 through 21,599 inclusive.
This selects the second half of each six-hour run to reduce running-in effects
and excludes the shutdown sample. The cutoff is our choice. It does not
establish steady state. Keep all eight tests without outlier removal.
Check contact area (5), pressure (6) and positive speed (13) in this window.

The compact file stores the count, sum, sum of squares and extrema of
corrected friction force (1) in millinewtons, plus final recorded distance
(14) and a SHA-256 of columns 9, 10 and 13 in row order as little-endian
64-bit floats. These sums preserve the sample RMS error for a constant
prediction. Its square equals squared bias plus population variance.

Fit the mean force of tests 555689–555692 divided by 16 N. Their individual
means span 4.4073–5.3253 N. The resulting sliding coefficient is 0.308029.
No readings from 555693–555696 enter the fit. For each reserved test,
bias is prediction minus measured mean. Relative RMS divides the RMS error
over all 10,800 readings by that test's measured mean.

| Held-out test | Mean (N) | Direct bias (N) | Direct RMS (N) | Direct RMS (%) | 240 Hz RMS (%) | 480 Hz RMS (%) |
| ------------- | -------: | --------------: | -------------: | -------------: | -------------: | -------------: |
| 555693        |   4.8173 |         +0.1112 |         0.1191 |           2.47 |           2.47 |           2.44 |
| 555694        |   4.7764 |         +0.1521 |         0.1546 |           3.24 |           3.23 |           3.20 |
| 555695        |   4.6443 |         +0.2842 |         0.2851 |           6.14 |           6.14 |           6.10 |
| 555696        |   4.8959 |         +0.0326 |         0.0468 |           0.96 |           0.95 |           0.93 |

## What the solver checks

At each rate the [guided slider](README.md#sliding-friction-bench) receives
the fitted coefficient, the 16 N load and the nominal 1 m/s sliding speed.
Run it once per rate, allow one second to settle and average the next second
of resistance weighted by simulation ticks. Rapier 0.12.0 produced 4.9283 N
at 240 Hz and 4.9266 N at 480 Hz. The largest difference from the direct
force was below 0.002 N, much smaller than the bias in any reserved test.
The slider checks constant sliding resistance. It does not reproduce the
rotating ring, six hours of wear, temperature changes or speed dependence.

Recorded speed spans 0.92–1.08 m/s in the selected windows, yet column 14
ends near 3,084 m versus the nominal 21,600 m. Ambient temperature in those
windows is 18.4–19.6 °C versus the stated 21–25 °C. The comparison uses
elapsed time and force without correcting either discrepancy. Resolve the
instrument records before using travel or temperature. Repeatability across
sessions, measurement uncertainty, static friction and tipping remain open.
