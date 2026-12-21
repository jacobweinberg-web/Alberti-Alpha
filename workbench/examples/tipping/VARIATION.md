# How sensitive is the predicted return?

The [weighted block](GEOMETRY.md) released at +2° nominally reaches −6.25°.
Under the illustrative deviations below, the model can also reach the opposite
tipping barrier. **The outcome is unresolved.** Three inputs can change the
outcome on their own. They are the centre of mass, the +Y edge and the release angle.

## Reproduce

From the repository root run the following PowerShell commands. The example
uses synthetic offsets purely to demonstrate sensitivity. Use drawing limits
or measured bounds for an actual part and keep a record of their source.

```powershell
$limits = New-TemporaryFile
@'
{
  "com_y_mm": [-1, 1],
  "negative_setback_mm": [0, 0.25],
  "positive_setback_mm": [0, 0.25],
  "height_mm": [-0.5, 0.5],
  "gyration_mm": [-0.5, 0.5],
  "angle_deg": [-0.1, 0.1]
}
'@ | Set-Content -LiteralPath $limits.FullName -Encoding ascii
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_geometry.py --angle-deg 2 --variation $limits.FullName
Remove-Item -LiteralPath $limits.FullName
```

Changing only `--angle-deg` gives these rounded results for the same bounds.

| Release | Model outcome over the declared inputs                        | Opposite margin in mm |
| ------: | ------------------------------------------------------------- | --------------------: |
|     +2° | Unresolved, 40 sampled returns and 35 opposite barrier events |      −0.228 to +0.247 |
|     −5° | Return to +1.18° through +1.68° in 270–347 ms                 |      +3.317 to +4.153 |
|     +5° | Reaches the opposite tipping barrier                          |      −1.509 to −0.919 |

## Inputs and interpretation

Every pair gives lower and upper **deviations** from the nominal value,
including zero. An omitted input stays fixed for this calculation.
`com_y_mm` moves the centre of mass along Y. A positive setback moves
the named edge inward. `height_mm` shifts the centre of mass vertically.
`gyration_mm` changes the central radius of gyration √(Iₓ/m).
`angle_deg` adds to the signed release about X, so +0.1° moves −5° to −4.9°.
The [Python API](../../engine/src/alberti_physics/variation.py) takes the nominal
angle in radians and the same named deviations as the JSON file.

Read `variation.classification` first. With no deviations it is `nominal_only`.
`complete` means a return in this model. The two barrier outcomes indicate
where the restoring swing fails. `no_transfer` means the assumed impact cannot
carry rotation onto the next edge. `loss_of_support` means that maintaining
the pivot would require a zero or tensile normal force within numerical
precision. An uncertain floor reaction, overlapping bounds, a release interval
containing upright, invalid geometry or a failed calculation give
`unresolved` with a reason. Reaching a barrier alone cannot establish a
physical overturn.

- `ranges` gives calculated intervals over the continuous input box.
  `first_margin_deg` measures angular clearance at release.
  `opposite_margin_mm` is the vertical rise to the opposite barrier less the
  rise available after impact. A positive value means the body lacks enough
  energy to reach that barrier. `amplitude_change_deg` subtracts the release magnitude from
  the opposite peak magnitude. An interval spanning zero leaves growth uncertain.
- `outcomes` counts distinct cases at nominal, corners and individual input
  endpoints. `examples` preserves one case per observed outcome.
  `sampled_ranges` includes each quantity only where defined. Sample counts
  give no probabilities. A narrow sampled range can coexist with an unresolved
  result.
- `contributors` varies one input at a time. It reports the outcomes
  and observed spans of quantities defined at nominal and both endpoints.
  At −5° the centre of mass has the largest individual peak span, about 0.38°.
  These spans omit interactions.

## Why a corner sweep can miss a change

Let a and b be positive arms in travel order, h the centre height, k = Iₓ/m + h²
and q the release magnitude. Shifting the centre increases one arm and decreases
the other. Their product can peak **inside** the input box, crossing the
transfer limit ab = k even when every sampled swing returns.

The calculation bounds each arm, h, k and q separately. After checking q
against atan(a/h), it checks the [minimum floor reaction](GEOMETRY.md#geometry-and-dynamics).
The quantity `2hR + max(0, R − 2h)²/3` increases with height h and
release rise R. Its upper bound must stay below the lower bound of k.
The next check compares ab with k. For ab < k the retained fraction is
cos²(atan(a/√k) + atan(b/√k)), decreasing with either arm and increasing
with k. Below the first barrier the rise a sin(q) − h(1 − cos(q)) increases
with a and q and decreases with h. Multiplying the two positive intervals
bounds the available rise on the opposite side. Compare it to √(b² + h²) − h
before inverting the rising branch for the return angle.

For a flight from angle q, setting the instantaneous angle to qu gives a time
integral proportional to √(Jq), with J the pivot inertia per mass. Its
denominator contains the square root of the integral of
a cos(qv) − h sin(qv) over v from u to 1. This restoring term increases with
a and decreases with h and q. Bounding J separately gives lower and upper
times for each flight. Independent intervals can be wider than any physically
realizable combination. Floating-point rounding and numerical integration
remain, and comparisons very close to a boundary are left unresolved.

These are effective support and mass-property variations. The calculation
does not rebuild each solid, check new contacts or establish the friction
needed for sticking. It excludes compliance, slip and model error.
No manufacturing distribution or measurement accuracy is assumed.
`engineering_verification` stays false.
