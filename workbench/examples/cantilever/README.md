# Rectangular cantilever study

For measured hollow-section data and limitations, see the
[S1-L1 comparison](../../CALIBRATION.md#stainless-cantilever).

## Repeated loading and support motion

Run `uv run --project workbench/engine --frozen python workbench/examples/cantilever/compare_measured.py`
from the repository root. See `diagnosis.cyclic_response` for a separate
retrospective check using the [same published specimen](https://zenodo.org/records/10829958).
The first two cycles (workbook rows 4 to 990) fit both models. The next four
cycles (991 to 2969) supply 1,979 later observations for scoring. Rising
zero-force crossings divide the cycles. The last partial cycle is excluded.
The original first-ramp comparison uses a different split.

Both models use force in N and a free displacement offset in mm. The affine
model fits one compliance. The history model adds a memory of previous force.
Starting at zero, clamp the previous memory to the current force plus or minus
a radius and retain that value for the next sample. Predict displacement from
the offset plus separate nonnegative multiples of force and memory. Select
the lowest fit error among radii from 5% to 95% of peak absolute fit force
in 5% steps. Carry memory across cycle boundaries. Only measured force and
past memory enter later predictions.

The affine model gave 0.427 mm RMS error on the later cycles. Memory reduced
it to 0.129 mm. The per-cycle errors grew from 0.109 to 0.148 mm, suggesting
the response is changing. These are comparisons within one run. No material
or clamp properties are assigned from this fit.

The affine slope exceeds the published-section prediction by 0.0414 mm/kN.
This residual combines all unmodeled motion, including possible sensor and
support effects. To isolate the mounting contribution, synchronize base
translation and rotation with tip motion and force on a fresh specimen.
Confirm what correction was already applied before subtracting base motion.
Repeat with a stiffer mounting fixture while holding the loading sequence fixed.

## Solid rectangular beam

From the repository root, run the example with illustrative material properties.

```powershell
Push-Location workbench/engine
uv run --frozen tcad structures ../examples/cantilever/study.json
Pop-Location
```

The beam is clamped at one end. A transverse force acts at the free end
along the height direction. Supply dimensions in mm, force in N, density
in kg/m³ and moduli and yield strength in MPa. The tangent modulus is
the slope after first yield. Zero selects ideal plasticity.

To use a trusted STEP file, append `--step path/to/beam.step`. Supply a
single solid rectangular block with length along X, width along Y and
height along Z. Omit the three dimensions from the JSON to use the STEP
dimensions. Declared dimensions must agree. Holes, fillets and angled
parts are outside this study. Material and load come from the JSON.

## Reading the output

At 500 N the linear trial reaches 300 MPa at the root, above the example
250 MPa yield strength. The bilinear model predicts about 4.043 mm of
tip motion and 0.043 mm of permanent set after elastic unloading.
Change the force to 100 N for an elastic comparison of 60 MPa and 0.8 mm.
The first unloaded bending frequency is about 203.85 Hz in both cases.

- `section_response` reports the elastic trial and a separate monotonic
  bilinear section calculation. Yield safety factor compares first yield
  with the elastic stress estimate. It is undefined at zero load.
- `elastic_mesh` gives a 16-element Euler-Bernoulli solution, including
  nodal displacements and three bending modes normalized to unit tip
  amplitude. These mode shapes give relative motion, not vibration amplitude.
- `elastic_crosscheck` checks elastic root stress, displacement and first
  frequency against closed forms and compares all three frequencies at
  8 and 16 elements. See [Euler beam matrices, Appendix B](https://pure.tue.nl/ws/files/3735999/748516.pdf#page=156)
  for the stiffness and consistent mass formulation.

Exit 0 means the elastic numerical checks agreed, including for a specimen
that yielded. Exit 1 indicates numerical disagreement and exit 2 invalid
input or an unsupported calculation. No outcome certifies the part.

## Limits

Use a length at least ten times the height. The study refuses tip rotation
above 0.1 rad, surface strain above 1% and ideal plastic collapse.
The mesh represents a beam line. It does not verify the plastic response.
The model omits shear deformation, gravity loads, attached masses, clamp
flexibility, torsion, stress concentrations, buckling, fatigue and fracture.
The modes describe an unloaded beam before yielding. No experimental
calibration or coupling to the motion solver is included.
