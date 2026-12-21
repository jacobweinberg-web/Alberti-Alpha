# How much does damping help predict measured force?

Adding a dashpot reduced held-out force RMS error from **117.52 to
104.42 N** at the heel and **127.15 to 122.92 N** at the forefoot.
The improvement appeared in all four held-out runs. The largest remaining
error was 226 N. These are axial measurements of an entire prosthetic foot
under preload. They cannot establish the local stiffness or impact damping
of a rocking block.

## Reproduce

From the repository root in PowerShell, download Matthew Justin Major's
[Raw instantaneous force-displacement data](https://doi.org/10.18131/g3-m86n-mn57)
(2021, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)).
The [reader](major.py) checks the SHA-256 of the original 24.6 MB ZIP
and reads ten CSVs directly from it.

```powershell
$archive = Join-Path $env:TEMP 'Major-RawData.zip'
Invoke-WebRequest -UseBasicParsing -Uri 'https://prism.northwestern.edu/api/records/qww0t-ayg56/files/RawData.zip/content' -OutFile $archive
uv run --project workbench/engine --frozen python workbench/examples/tipping/contact/major.py $archive --out "$env:TEMP/major-contact"
```

The command prints JSON with fit parameters, force errors by run and
results for two alternate derivative windows. The optional `--out`
directory receives `major-heel.json` and `major-keel.json`, each an
`alberti.contact/1` input for the primary window.

## What was measured

The [experimental methods](https://journals.plos.org/plosone/article?id=10.1371/journal.pone.0262910)
describe an Instron 8800 loading the unshod College Park Accent against
a roller-supported plate. The heel used a 15° decline and the forefoot
(`Keel` in the archive) a 20° incline. For each orientation the machine
cycled from 100 to 1230 N and back twice at a nominal 200 N/s. The
first cycle settled the assembly. The five runs per orientation are
technical repeats on the same device.

The reader uses `RawData/College Park/CollegePark_Barefoot_{Heel,Keel}`
and splits whole files by ascending test number before fitting.

| Orientation | Fit tests | Held-out tests | Fit samples | Held-out samples |
| ----------- | --------- | -------------- | ----------: | ---------------: |
| Heel        | 99–101    | 102, 103       |       3,337 |            2,229 |
| Forefoot    | 94–96     | 97, 98         |       3,338 |            2,215 |

In each file, the final 0.5 s of step 4 provides the mean position and
preload. Steps 5 and 6 contain the second loading and unloading ramps.
Each step starts with a duplicated reading when elapsed time resets.
Keep one copy per total timestamp. Positions are in mm and compression
is positive as the position decreases. Subtract each position from the
datum and reverse the load sign to get absolute compressive force in N.
Keep small negative displacement increments around the preloaded datum.

Estimate closing speed by fitting a straight line to displacement against
recorded time within ±100 ms of each sample, truncating the window at
the cycle ends. The interval varies from 1 to 11 ms. The machine's
200 N/s setting controls force, so it cannot supply a displacement rate.
The [fitter](../../../engine/src/alberti_physics/contact_calibration.py)
uses SI units and predicts force from the preload plus spring and dashpot
terms. Its spring-only comparison refits stiffness on the same samples.

## Held-out runs

Errors below are predicted minus observed. The pooled RMS values above
weight each reading equally. The damped model overpredicts on average
in every held-out run.

| Test        | Spring RMS (N) | Damped RMS (N) | Damped bias (N) | Damped max absolute (N) |
| ----------- | -------------: | -------------: | --------------: | ----------------------: |
| Heel 102    |         117.72 |         104.45 |          +21.98 |                  209.80 |
| Heel 103    |         117.32 |         104.39 |          +18.98 |                  214.91 |
| Forefoot 97 |         127.89 |         123.63 |          +35.10 |                  223.97 |
| Forefoot 98 |         126.40 |         122.20 |          +33.40 |                  225.68 |

Changing the slope window modestly affects the fitted coefficients.
Each entry uses the same three fitting runs per orientation.

| Window radius | Heel k (N/m) | Heel c (N·s/m) | Forefoot k (N/m) | Forefoot c (N·s/m) |
| ------------- | -----------: | -------------: | ---------------: | -----------------: |
| 50 ms         |       98,343 |         31,421 |           37,799 |              7,335 |
| 100 ms        |       98,344 |         31,450 |           37,800 |              7,344 |
| 200 ms        |       98,346 |         31,398 |           37,800 |              7,364 |

The fits cover up to 9.63 mm of additional heel travel and 24.49 mm
at the forefoot. The primary fitted speeds range from −3.86 to +3.33 mm/s
and −9.94 to +10.63 mm/s respectively. The single imposed loading rate
cannot separate speed-dependent losses from other sources of hysteresis.
The tests also omit lift-off, recontact and simultaneous loading of both
ends. Use these results to check force prediction under measured motion
only. They provide no validation of a free rocking trajectory.
