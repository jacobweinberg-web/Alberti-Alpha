# Measured geared motor comparison

The [motor A](motor_A.json) and [motor B](motor_B.json) files are derived from
Wallace dos Reis, Couto and Morandin Junior,
[Permanent Magnet Direct Current Worm Geared Motor Data, version 2](https://doi.org/10.17632/2rkpsss6fd.2)
(2021), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
Keep this attribution with the derived data. See the [experimental protocol](https://pmc.ncbi.nlm.nih.gov/articles/PMC8752902/)
for instrumentation and pulley geometry.

Read the [encoder and tachometer checks](SPEED.md) before using these
speeds. A [startup comparison](../pulley_lift/README.md#startup-and-load-pickup)
tests how well the drive predicts travel during acceleration.

The [cam experiment](CAM.md) uses separate shaft and follower encoders.
The [NIST stage](paired/README.md) tests how well carriage acceleration
can recover travel when a second position sensor is unavailable.

From the repository root, choose fresh output directories.

```powershell
uv run --project workbench/engine --frozen python -m alberti_physics calibrate fit workbench/examples/actuator_calibration/motor_A.json --out motor-a-results
uv run --project workbench/engine --frozen python -m alberti_physics calibrate fit workbench/examples/actuator_calibration/motor_B.json --out motor-b-results
```

Both commands should exit 1. Each motor has one held-out trial above the
exploratory 40 rpm absolute limit. A replay with the reported evidence hash
should also exit 1. Exit 2 indicates invalid input or a replay error.

| Motor | Fit trials | Held out | RMS error (rpm) | Largest miss (rpm) | Trials above 10% relative error |
| ----- | ---------: | -------: | --------------: | -----------------: | ------------------------------: |
| A     |         22 |       20 |           28.23 |              40.40 |                               5 |
| B     |         28 |       22 |           30.35 |              42.13 |                               5 |

Each motor has a separate fit. We selected the full-duty blocks on the
StepLoaded sheets. Each sample averages 75 encoder speed readings over
[0.50, 1.25) seconds of one complete trial, using the workbook clock.
We averaged terminal voltage over the same interval and recorded it with
the source header location. Load torque is mass in kg times 9.81 m/s^2
times 0.0061 m (equation 5). We fit 1 and 2 kg and reserved all 3 and
4 kg trials for extrapolation. RMS weights trial means equally. Relative
error divides each absolute miss by that trial's measured mean speed.

The line overpredicts both heavier loads. Full PWM does not guarantee
constant terminal voltage, the window may include drift, and the load
approximation ignores acceleration and cable mass. This is a retrospective
screen of the drive law. The derived stall and no-load values are extrapolations.
Do not treat them as measured ratings or a build approval.
The [encoder check](../pulley_lift/README.md#encoder-check) also applies here.
The full-duty 1 kg trial at LA53:LB127 on StepLoaded-MotorA records
174,666 counts in 0.740312 seconds, about 236,000 counts/s.

## Voltage-aware comparison

Run from the repository root. The report includes each reserved trial,
the input hashes, fitted parameters and errors in rpm.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/actuator_calibration/compare_voltage.py
```

| Speed model                                        | A RMS (rpm) | B RMS (rpm) | Trials above 10% | Above 40 rpm |
| -------------------------------------------------- | ----------: | ----------: | ---------------: | -----------: |
| Existing load-only fit                             |       28.23 |       30.35 |         10 of 42 |            2 |
| Forecast terminal voltage from load                |       28.21 |       30.34 |         10 of 42 |            2 |
| Use the measured terminal voltage during each lift |       22.40 |       24.35 |          0 of 42 |            0 |

The [comparison](compare_voltage.py) uses the steady-state
[DC motor equations](https://www.engr.siu.edu/staff/spezia/Web438A/Lecture%20Notes/lesson14et438a.pdf#page=3).
With constant flux, fixed gearing and no explicit friction offset, speed
in rpm is approximated by `max(0, gain * terminal_V - loss * torque_Nm)`.
For each motor, least squares on the 1 and 2 kg trials estimates gain and
loss. The same training set supplies a separate linear voltage forecast
`intercept_V - droop * torque_Nm`. Both fits retain the original split.

The forecast still overpredicts heavy lifts. Substituting a linear voltage
forecast into the speed law gives another straight line over the moving
range. With just two training loads it captures little extra information.
The last row is a retrospective diagnostic. It uses voltage measured
during the 3 and 4 kg trials, information a CAD simulation would need from
an external source. It cannot validate a pre-build forecast. Test more
load levels at independently controlled voltages before changing the
production drive law. Neither model covers thermal drift or startup.

## Regenerate the inputs

Download the [dataset ZIP](https://data.mendeley.com/public-api/zip/2rkpsss6fd/download/2)
and extract MotorsData_rev.xlsx. In an empty directory run
`python <path-to-extract_motors.py> <path-to-MotorsData_rev.xlsx>`.
The [importer](extract_motors.py) checks the published workbook SHA-256
before reading its fixed worksheet layout. It only uses the Python
standard library and refuses to replace existing outputs.
