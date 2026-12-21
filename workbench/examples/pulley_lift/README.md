# Pulley lift calibration

## Original 90% duty comparison

From the repository root with the viewer dependencies installed, run

```powershell
python workbench/examples/pulley_lift/compare.py
```

The [dos Reis, Couto and Morandin Junior dataset](https://doi.org/10.17632/2rkpsss6fd.2)
is licensed [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
The derived JSON contains means and travel traces from the two StepLoaded
sheets in version 2. To reproduce it, download the [original ZIP](https://data.mendeley.com/public-api/zip/2rkpsss6fd/download/2).
From an empty directory run `python <path-to-extract.py> <path-to-MotorsData_rev.xlsx>`.
The extractor pins the workbook checksum. IDs combine motor, column and header row.

The 90% command is PWM 229 of 255. It uses separate records from the full-duty
voltage study. For each motor, the 1 and 2 kg mean speeds determine a straight
line against load. Each trial contributes one mean from samples 50 through 100.
The zero-load intercept sets slide speed. The zero-speed intercept sets force.
Both are extrapolations. The viewer receives only these ratings and simulates
3 and 4 kg at 240 and 480 Hz under gravity using the shared motorized slide.
The 800 mm range keeps the end stop outside the comparison window.

Following [equations 1 and 5](https://pmc.ncbi.nlm.nih.gov/articles/PMC8752902/),
convert encoder counts using 1,800 pulses per revolution, 17:1 reduction and
a 6.1 mm effective radius. Positive winding corresponds to decreasing counts.
Time and travel start at the last zero PWM sample before the step. We interpolate
the prediction at the next 100 recorded timestamps without shifting the start.
The actual step can occur within one sampling interval of this reference.

The 46 training trials and 42 heavier trials come from the same two motors.
Mean absolute endpoint error was 3.28% at 240 Hz and 3.29% at 480 Hz. B-KN427
exceeded 10% at both rates. The mean of the per-trial RMS travel errors was
4.32 and 4.32 mm respectively. A successful command means the report was
computed. It cannot approve a design.

The slider represents ideal cable transmission and a guided weight. We do
not know pulley inertia, cable stretch, slip or payload sway. Encoder travel
cannot verify those effects. Independently record payload height and shaft
rotation on the same clock to test the transmission assumption. A separate
[robot arm trial](../robot_arm/HARDWARE.md) is still needed.

## Load coverage and low-speed errors

The same workbook provides additional runs at 50%, 70% and 80% PWM.
[sweep.json](sweep.json) uses the dataset and attribution above. It preserves
trial IDs, speed means, peak interval count rates and reserved heavy travel
as elapsed microseconds and counts from the last zero command. To regenerate
the file, run the extraction command above with `--sweep` in an empty directory.

Run from the repository root with viewer dependencies installed. Use new
directories for the calibration inputs and archives.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/pulley_lift/compare_sweep.py
uv run --project workbench/engine --frozen python workbench/examples/pulley_lift/compare_sweep.py --inputs sweep-inputs
uv run --project workbench/engine --frozen tcad physics calibrate fit sweep-inputs/motor_A_80.json --out sweep-a-80
uv run --project workbench/engine --frozen tcad physics calibrate fit sweep-inputs/motor_A_50.json --out sweep-a-50
```

For each motor and mass, the first half of the trials in workbook order,
rounded down, supplies the fit. The rest are reserved. Each speed is the mean
of 75 readings over [0.50, 1.25) seconds on the workbook clock. The limits
are 40 rpm and 10% of the measured mean. The viewer simulates each fitted
drive at 3 and 4 kg. It receives the ratings and mass only. Score travel at
the same 100 timestamps and with the same conversion as the 90% study above.

At 80% duty (204/255), all three policies use the same 21 reserved heavy trials.
The light fit uses only 1 and 2 kg. The shared fit adds 46 light trials at
70% duty (178/255) with a separate intercept and a common load slope per motor.
The full-range fit uses the 80% training subset at all four masses.

| Fit          | Heavy speed RMS (rpm) | Misses over 40 rpm | Misses over 10% | Mean absolute endpoint error at 240 / 480 Hz |
| ------------ | --------------------: | -----------------: | --------------: | -------------------------------------------: |
| Light loads  |                 30.53 |                  5 |              10 |                              10.14% / 10.16% |
| Shared slope |                 28.45 |                  3 |              10 |                              10.09% / 10.09% |
| Full range   |                 10.96 |                  0 |               0 |                                2.75% / 2.76% |

The pooled improvement comes from motor B, whose heavy speed RMS fell from
40.93 to 7.98 rpm. Motor A rose from 10.71 to 13.49 rpm. All 45 reserved
80% repeats met the two nominal speed limits with the full-range fit.
They test repeatability at measured loads on these two motors. The original
[full-duty extrapolation failures](../actuator_calibration/README.md) still stand.

At 50% duty (127/255), a separate fit uses just 3 and 4 kg. All 20 reserved
speeds met the absolute limit, but eight exceeded 10%. The two 50% calibration
commands (A and B) therefore exit 1. Nine travel endpoints exceeded 10% at
both simulation rates. In a follow-up diagnostic on motor B at 4 kg, by
sample 20 the simulated cable had traveled 19.44 mm less on average than
the encoder indicated at 240 Hz. The final shortfall was 22.82 mm.
The steady-speed test misses much of this startup discrepancy.

## Startup and load pickup

At 50% PWM the steady fit missed much of motor B's early winding. We tested
two possible explanations. Does the rotor slow acceleration? Could the
drum first turn without lifting the weight? Run the comparison from the
repository root with viewer dependencies installed.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/pulley_lift/compare_startup.py
```

[startup.json](startup.json) retains the first 20 timestamps and encoder
counts of the 39 heavy training lifts from the same attributed workbook.
Regenerate it with the original extraction command and `--startup`. Keep
the full-range steady ratings and the existing split. Minimize squared
winding residuals over these first 20 samples per trace (about 0.2 s).
Fit one effective rotating inertia per motor across both masses and duty
cycles. In the pickup variant, also fit a time per motor, mass and duty
cycle between zero and the earliest twentieth sample in that group.
The 41 reserved traces keep their original timestamps. Their errors were
already known when we chose these hypotheses. This is a retrospective test.

The [step response](../../engine/src/alberti_physics/startup.py) uses SI
units. With drum radius `r`, equivalent rotor mass `M = J/r²` and drive
slope `b = stall force / free speed`, the unloaded drum obeys
`M dv/dt = stall force − b v`. At pickup, momentum balance with the
stationary payload of mass `m` gives `v_after = M v_before / (M + m)`.
The inelastic capture dissipates `m v_before v_after / 2` joules. The
loaded equation is `(M + m) dv/dt = stall force − b v − m g`. Integrate
each phase exactly. Drum travel includes free winding. Payload rise begins
at capture. The model excludes overhauling loads, cable elasticity and
electrical transients.

| Duty and model | Trials | Mean absolute error at sample 20 | Mean trace RMS | Mean absolute endpoint error | Over 10% |
| -------------- | -----: | -------------------------------: | -------------: | ---------------------------: | -------: |
| 50% original   |     20 |                          6.81 mm |        8.34 mm |                       12.99% |        9 |
| 50% pickup     |     20 |                          1.83 mm |        3.41 mm |                        6.52% |        5 |
| 80% original   |     21 |                          2.00 mm |        3.21 mm |                        2.75% |        0 |
| 80% pickup     |     21 |                          1.47 mm |        3.29 mm |                        2.92% |        0 |

These are 240 Hz winding estimates. The report also includes 480 Hz and
per-motor scores. At 50% the improvement came from B (19.85% to 5.45%).
A worsened (6.13% to 7.60%). Both taut fits reached the lower bound of
zero inertia. The pickup fit gave effective inertias of 0.000608 and
0.000454 kg m² for A and B. For a separate numerical check, supply these
positive inertias to both the shared Rapier slide and the exact solution
with the weight engaged from the start. Their largest travel difference
was below 0.108 mm over all eight combinations at both rates.

Only the analytical experiment includes pickup. For B at 4 kg and 50% PWM
it infers 17.07 mm of free winding over 118 ms. The encoder cannot
distinguish that from other startup effects. Neither the estimated inertia
nor the pickup time is a measured property. No CAD defaults change.

## Encoder check

The [published setup](https://data.mendeley.com/datasets/2rkpsss6fd/2)
names an E6B2-CWZ6C. Its [specified maximum response](https://www.ia.omron.com/products/family/487/specification.html)
is 100 kHz. The [acquisition sketch](https://github.com/WallaceP/ArduinoDCMotorDataAcquisition/blob/main/StepsLoadDataAquisition.ino#L50-L78)
selects one count per quadrature cycle. Under that assumption, all 88 trials
at 80%, all 46 supplemental trials at 70%, and 23 of 39 trials at 50% have
at least one interval above 100,000 counts/s. The screen divides absolute
count changes by actual elapsed time from startup through the last speed
sample. It keeps every trial and the authors' conversion. A discrepancy
could reflect device configuration, timing or counting. It supplies no
reliable correction factor. Verify output speed independently with a
tachometer and track actual payload height before using these numbers as
hardware accuracy evidence.

See the [electrical cross-check and separate tachometer trial](../actuator_calibration/SPEED.md).
