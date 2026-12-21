# Compare a recorded cup lift with the simulation

Use this after [running the accuracy sweep](../../PHYSICS.md#accuracy-sweep)
with the exact arm GLB. Each comparison covers one release. No physical
measurements are supplied. The blank [template](hardware.template.json)
is deliberately incomplete.

## Record a release

1. Pin the model and settings before the test. Keep the GLB, sweep JSON,
   raw recording and calibration notes together. Use the same motor,
   voltage, mass distribution, elbow, mounting and cup attachment as the
   simulation. The stronger example assumes the cup moves rigidly with
   the forearm. A loose cup is a different experiment.
2. Use a calibrated vertical position sensor or calibrated video that
   tracks the cup centre of mass in world Z, positive upwards. Keep
   perspective and out-of-plane motion within the calibration bounds.
   Record a synchronized drive trigger independent of observed movement.
3. Record from rest at the trigger through 0.5 seconds for `arm_cycle`
   or 1.5 seconds for `arm_hold`. Match the commanded trajectory in the
   [arm walkthrough](README.md). Aim for at least 120 samples per second.
   Keep repeats separate. Reserve independent releases for checking a
   model after tuning and retain every attempt.
4. Copy the template per release. Set `source` to `measured` only for
   real data or `synthetic` for a dry run. Fill in the trial ID, setup,
   instrument and raw recording reference. Record actual dimensions,
   masses, drive profile, supply, surface and calibration in the notes.
   Enter the lowercase SHA-256 of the matched GLB as `model_sha256`.
5. Enter times in ms or s and heights in mm or m. The first timestamp
   must equal `trigger_time`. Add the remaining samples in increasing
   order. Include the endpoint within timing uncertainty. The file needs
   at least two observations after the trigger. Sparse data may miss peaks.
6. Declare positive absolute uncertainty bounds in the same units.
   `rise_uncertainty` covers the difference between two heights including
   baseline error. `time_uncertainty` covers elapsed time including trigger
   synchronization. Determine these independently of simulation errors.

## Run the comparison

In PowerShell from the repository root, substitute your own paths.

```powershell
(Get-FileHash C:\bench\model.glb -Algorithm SHA256).Hash.ToLowerInvariant()
python workbench/examples/robot_arm/compare_hardware.py C:\bench\accuracy.json C:\bench\trial01.json |
  Set-Content -Encoding utf8 C:\bench\trial01-report.json
$LASTEXITCODE
```

The comparator subtracts the trigger height and excludes that forced zero
from error statistics. It linearly interpolates each simulation at the
recorded elapsed times without fitting a lag or extrapolating. The two
runs use 240 and 480 Hz at eight solver iterations. Residuals are predicted
rise minus recorded rise in metres. Bias, RMSE and maximum absolute error
weight each observation equally.

Each observation gets an interval spanning the simulated trajectory over
the timing bound, clipped to the experiment. The interval includes interior
turning points. `excess_m` is the remaining gap after adding the rise bound.
Exit 1 means at least one observation is outside the bounds in either run.
Exit 2 means invalid data. Exit 0 means no discrepancies detected at the
sampled times. These intervals do not include numerical or model uncertainty.

The report records the input hashes and declared source. It cannot
authenticate the recording, source label or model identity against the
physical apparatus. It never grants engineering verification, including
when both traces agree with the recorded data.
