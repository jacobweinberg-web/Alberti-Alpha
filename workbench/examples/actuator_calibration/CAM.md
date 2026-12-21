# Predicting measured follower travel from shaft rotation

The two encoders on the [Ghent cam rig](https://github.com/wannesdegroote/cam-follower-dataset)
record shaft angle and follower position simultaneously. At 480 Hz, allowing
the follower to leave the cam and including the published guide resistance
reduced the average trace error from **4.57 mm to 1.93 mm**. Resolving
contact events between samples made predicted travel much more consistent
under refinement, with **1.96 mm** mean error. Individual misses still
exceeded 28 mm. This experiment tests the transmission given the
measured shaft motion. It cannot verify a motor forecast, the scale of the
[pulley encoder](SPEED.md), or the motion of a suspended weight.

## Reproduce

Download the [source ZIP at the tested revision](https://codeload.github.com/wannesdegroote/cam-follower-dataset/zip/5b6285493bf00c14dddd19a520fe947615290ed7)
and save it outside the checkout. From the repository root run

```powershell
uv run --project workbench/engine --frozen python workbench/examples/actuator_calibration/compare_cam.py C:\bench\cams.zip
```

The [script](compare_cam.py) checks a digest of the individual SHA-256
digests of `parameters.csv` and `exp1.csv` through `exp1600.csv` in numeric
order. It reads the original files in memory. The source repo has no
explicit redistribution license, so we include the analysis only.
The JSON reports the split, every reserved run, errors by voltage and the
worst changes with step rate. A successful exit means the comparison ran.
All variants leave `engineering_verification` false.

## Inputs and split

[De Groote, Van Hoecke and Crevecoeur](https://backoffice.biblio.ugent.be/download/8720596/8720973)
describe a springless, gravity-loaded follower driven by a geared DC motor.
The [data description](https://github.com/wannesdegroote/cam-follower-dataset/blob/5b6285493bf00c14dddd19a520fe947615290ed7/README.md)
lists a 2 µm linear encoder and 2 kHz sampling. The paper lists 10,000
rotary encoder lines and the repository lists 1,000. We use the published
angles in radians and make no conversion from counts.

- Use rows 0, 1 and 4 of each experiment for seconds, angle and actual
  follower travel in metres. Unwrap angle before interpolating. Ignore
  derived velocity, acceleration, the separate nominal profile and
  detachment labels. No position offset, phase or delay is fitted per run.
- Retain all samples on a uniform grid between recorded endpoints. Four
  long records (481, 1141, 1361 and 1441) have repeated printed times
  past 10 seconds. The largest change to a timestamp was 0.798 ms.
- For each of 20 cam designs choose the lowest voltage at the lightest mass
  (0.7325 kg) with at least a full revolution of angular coverage. Thirteen
  qualify at 3.6 V and seven at higher voltages. Fit a periodic displacement
  profile by least squares using an intercept and 12 sine/cosine pairs.
  Twelve harmonics allow three oscillations across the shortest rise.
  The fit can absorb manufacturing differences, registration, and any
  dynamic error in this reference run.
- Reserve all remaining runs, including 95 with less than one full turn.
  There are four follower masses and 20 drive voltages. This is a
  retrospective comparison on familiar cams. We inspected sample files
  before choosing the protocol, and added the published friction model
  after seeing the gravity-only errors.

## Fixed-step controls

The [reference models](../../engine/src/alberti_physics/follower.py) use
the same shaft recordings. The ideal profile follows the paper's cycloidal
rise and return (equation 10). The rigid estimate assumes uninterrupted
contact with the fitted profile. The two dynamic estimates allow separation
and plastic recapture. They assume contact for the first two grid points.

During free motion, update vertical momentum for gravity, then apply
Coulomb resistance and viscous damping implicitly. The next position is
the higher of the resulting free position and the moving cam surface.
Contact can push the follower up but cannot pull it down. The guided
variant uses the paper's experimentally identified 0.5 N Coulomb resistance
and 12 N s/m damping (section II.B and equation 2). Neither value was
optimized on these traces. There is no rebound or feedback to the motor.

Sample the angular input on a uniform grid with the nearest whole number
of intervals for each requested rate and interpolate the simulated travel
back to the observations. Compute RMS displacement error within each run
and give every run equal weight.

| Reserved records         |  Runs | Cycloidal | Fitted rigid | Gravity at 480 Hz | With guide at 480 Hz |
| ------------------------ | ----: | --------: | -----------: | ----------------: | -------------------: |
| All                      | 1,580 |  5.447 mm |     4.572 mm |          3.442 mm |             1.927 mm |
| At least a full turn     | 1,485 |  5.619 mm |     4.859 mm |          3.656 mm |             2.044 mm |
| Partial coverage         |    95 |  2.756 mm |     0.098 mm |          0.098 mm |             0.098 mm |
| Highest voltage (10.8 V) |    80 | 18.595 mm |    18.031 mm |         13.424 mm |            10.186 mm |

The guided estimate beat the fitted rigid one in 986 runs. In 516 runs
it improved by over 1 mm and in two it worsened by over 1 mm. The worst
guided result was experiment 1280 (70 mm cam, 1.3067 kg, 10.8 V).
Its 31.23 mm RMS error exceeded the rigid estimate's 25.28 mm.

**Step sensitivity remains significant for the fixed-step model.** Guided averages were 1.903,
1.927 and 1.939 mm at 240, 480 and 960 Hz. Comparing the predicted paths
directly at 480 and 960 Hz gives over 1 mm RMS disagreement in 51 runs,
up to 17.44 mm in experiment 1279. The 1 mm count is descriptive. Small
changes in the overall mean cannot establish convergence of individual
trajectories. The model cannot by itself distinguish real separation
from timing, guide, profile or impact errors.

## Continuous contact and free flight

The event model starts in contact at the prescribed surface velocity.
It uses the same profile and guide coefficients. To separate encoder noise
from integration error, smooth the unwrapped shaft angle once on the
acquisition clock. Use a centred Gaussian of standard deviation
1/(2π × 120 Hz) or 1.326 ms, extending the end readings as constants.
At the coarsest grid's Nyquist frequency this retains about 61% of the
amplitude. This is an offline preprocessing choice, not a measured transfer
function. The control runs remove this filter and double its width.

Interpolate this angle by a cubic spline. At each rate evaluate the Fourier
surface and its velocity using the chain rule. Between these knots the
prescribed surface s is a cubic with matching position and velocity at
both ends. For mass m, dry resistance F and viscous coefficient b, the
upward support required to stay in contact is
`m(s″ + g) + b s′ + F sign(s′)`. Split at velocity reversals and extrema
of this force. Release at the first transition into negative force.

In flight, integrate `m v′ = −mg − bv − F sign(v)` analytically until
rest or impact. At rest the guide holds if F ≥ mg. On each constant-sign
interval the third derivative of the gap is monotone. Isolate extrema
successively down to the gap, then bracket its first closing zero. This
also catches a cam that passes through the unimpeded flight path and
retreats before the next knot. Plastic capture matches the new cam
velocity. A negative required force can cause immediate release again.
Evaluate flight or contact directly at the measurement times.

### Refinement on the same 1,580 reserved runs

The first two rows use the original displacement update. The middle row
isolates the effect of filtering and spline interpolation of the encoder.
All entries are in millimetres except the run count. The last three
columns compare the two predicted paths to one another.

| Guided prediction | Measured RMS at 480 Hz | Measured RMS at 960 Hz | Mean path RMS difference | Worst difference | Runs over 1 mm |
| ----------------- | ---------------------: | ---------------------: | -----------------------: | ---------------: | -------------: |
| Original          |                  1.927 |                  1.939 |                   0.1284 |           17.435 |             51 |
| Filtered grid     |                  1.929 |                  1.944 |                   0.0485 |            7.494 |              9 |
| Filtered events   |                  1.961 |                  1.961 |                   0.0028 |            0.674 |              0 |

Three event predictions still changed by over 1 mm between 240 and
480 Hz. At 960 Hz the largest measured error was 28.55 mm in run 1380.
The finer event treatment slightly worsened the average measured error.
Removing the filter changed 94 event predictions by over 1 mm RMS
(maximum 18.69 mm in run 1260). Doubling its width changed 47 by over
1 mm (maximum 15.19 mm in run 1239).

**Travel convergence does not establish event convergence.** At 480 and
960 Hz the release counts differed in 462 runs. Both rates found a
release in 961 runs and a capture in 869. Among these paired detections
the median absolute first-event differences were 0.0321 ms and 0.0038 ms
respectively. First releases differed by over 1 ms in 58 cases and first
captures in 70. Only one rate detected any release in eight more runs
and any capture in eleven. Comparing the first occurrence can pair different
physical cycles. No gap threshold hides brief events. No measured contact
times were used to validate these event labels.
