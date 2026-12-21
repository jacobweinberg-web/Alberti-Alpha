# Motor encoder and carriage motion

Does motor-side travel predict how far the carriage moves? We assume a
rigid transmission, so each signed change in encoder-reported position
predicts the same change at the carriage. This needs no fit. All 300 strokes
agreed on the final direction. **The inertial displacement estimate drifts
too much to calibrate mechanical slip.** The separate laser measurements
below illustrate why that distinction matters.

## Replay

From the repository root run the [comparison](compare.py) on the two
bundled tables. Python 3.11 or newer suffices.

```powershell
python workbench/examples/actuator_calibration/paired/compare.py
```

For an independent extraction download [20170418.zip](https://data.nist.gov/od/ds/6EF435207EF17114E0532457068155831934/20170418.zip)
(319 MB). Use the engine environment for NumPy and SciPy.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/actuator_calibration/paired/compare.py --archive .\20170418.zip
```

Both commands check the CSV hashes after normalizing newlines. The archive
option also verifies the published archive SHA-256, calculates the two
tables from the original readings and requires a match. A successful run
means that the comparison ran. It never gives engineering approval.

## Simultaneous measurements

[Gregory W. Vogl's linear axis experiment](https://doi.org/10.18434/T4/1502585)
recorded the motor encoder and an accelerometer attached to the carriage
during each stroke. The [catalog](https://catalog.data.gov/dataset/linear-axis-testbed-rail-degradation-experiment-01)
confirms simultaneous acquisition. The [data description](https://data.nist.gov/od/ds/6EF435207EF17114E0532457068155831934/README.pdf)
specifies seconds, metres and m/s² for the channels used here. We use the
entire first stage, before intentional rail damage. There are 50 positive
and 50 negative X movements at each speed, on one machine. We kept every
run and chose the analysis after inspecting run 01 in each group.

The [stroke table](strokes.csv) takes columns 1 and 2 (time and X) of
`Position.txt` and `Accelerometers.txt` in each run under
`20170418/Test 01/Sensor Box Data/X`. The encoder reports linear travel
already. Neither raw shaft counts nor the shaft-to-axis conversion is
verified here. The carriage accelerometer provides an independent signal
for estimating displacement, with no observation of absolute position.

- Use each file's recorded seconds on the assumption of a common time
  reference. Subtract the first encoder timestamp from both clocks.
  No time shifts, sign changes or rescaling are fitted. We cannot verify
  channel latency or clock accuracy. Accelerometer samples are about
  0.62 ms apart. The largest gap between encoder samples was 74.06 ms.
- Integrate from 0.25 s before the encoder record through 0.25 s after
  it, using all accelerometer samples inside that interval. Estimate an
  initial constant X offset from the mean between 2 s and 1 s before
  the record. Integrate the remaining acceleration twice by trapezoids
  at the actual timestamps, assuming zero starting speed.
- For the main estimate also require zero speed at the end of the padded
  interval. With elapsed time `t`, total duration `T` and terminal drift
  `v(T)`, subtract `v(T) t² / (2 T)` from integrated displacement. This
  is equivalent to subtracting a constant residual acceleration bias. The
  initial offset then cancels. Neither encoder distance nor nominal travel
  sets the terminal position.
- Interpolate the IMU displacement onto the encoder timestamps and subtract
  each series' own first position. Use signed millimetres. Errors are
  encoder prediction minus inertial estimate. Trace RMS gives equal weight
  to each recorded encoder sample. Endpoint RMS gives equal weight to each
  stroke. Report both a 0.5 s padding variant and a separate estimate
  using only the initial offset, with no terminal velocity constraint.

| Nominal mm/s | Mean encoder mm | Mean inertial mm | Endpoint RMS mm | Wider padding RMS mm | Initial offset only RMS mm |
| -----------: | --------------: | ---------------: | --------------: | -------------------: | -------------------------: |
|          +20 |        +321.939 |         +356.510 |          34.740 |               35.019 |                    212.293 |
|          −20 |        −321.910 |         −360.814 |          39.054 |               39.363 |                    146.937 |
|         +100 |        +321.923 |         +327.017 |           5.099 |                5.156 |                     12.508 |
|         −100 |        −321.932 |         −327.554 |           5.626 |                5.681 |                      3.047 |
|         +500 |        +321.938 |         +326.187 |           4.260 |                4.192 |                      4.402 |
|         −500 |        −321.957 |         −326.310 |           4.358 |                4.304 |                      4.011 |

The startup check takes the first encoder reading at or after 200 ms
(200.16–239.19 ms). The time origin is the start of recording. The command
edge is unknown. At +500 and −500 mm/s the startup RMS disagreements
were 5.80 and 5.31 mm. At +20 mm/s the estimated mean displacement was
−0.080 mm even though the encoder mean was +0.019 mm. Two encoder readings
were zero and the other 48 had opposite signs to the estimate. Using
only the initial offset reduced that group's startup RMS from 0.101 to
0.017 mm but increased endpoint RMS sixfold. The rest constraint uses
future information and can introduce apparent motion near the start.

## Independent laser check

[Laser sweeps](laser.csv) came from the same stage's
`Reference Data/X/API_6DLSP.pos`. These were **different runs** at
discrete positions. For each of ten sweeps per direction we check all
321 positions, subtract the first reading, and compare nominal travel
with measured laser travel. All 6,420 status codes were zero. Across
320 mm, endpoint RMS errors were 0.029 mm in +X and 0.055 mm in −X.
These are stationary comparisons to nominal positions. They cannot
correct the moving trajectories or establish their dynamic accuracy.

Offset drift, a change of gravity projection, vibration and timestamp
errors can all contribute to the inertial discrepancy. It cannot isolate
drive compliance, slack or pulley winding. A lifting test still needs
synchronous shaft rotation and a direct payload position measurement.

## Attribution and modifications

The National Institute of Standards and Technology (NIST) created the
source data, [Linear Axis Testbed – Rail Degradation Experiment 01](https://doi.org/10.18434/T4/1502585).
See [NIST data licensing and disclaimer](https://www.nist.gov/open/license).
On 2026-12-20 we extracted stage 1, integrated X acceleration, calculated
travel and error summaries, converted lengths to mm and rounded derived
floating-point columns to six decimal places. The tables and conclusions
are our analysis. No NIST endorsement is implied.
