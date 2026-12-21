# Predict the next peak from a CAD design

The [weighted block](weighted_block/design.yaml) combines equal volumes of PLA
and steel. Release it from rest at +2° and the planar model predicts a return
to −6.25° in 421 ms. From −2° the same block returns to +0.73° in 153 ms.
Both impacts retain 88.83% of kinetic energy. The shorter arm lets the mass
centre rise more slowly with angle, so a larger return angle can still cost
less energy.

## Run it

From the repository root, run the [offline calculation](compare_geometry.py).
**Use trusted designs only.** It executes the design's Python sources through
the TCAD build pipeline in a temporary copy. It leaves the original build
directory alone.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_geometry.py --angle-deg 2
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_geometry.py --angle-deg -2
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_geometry.py --design workbench/examples/tool_organizer
```

Use `--design` for a different folder containing `design.yaml`. Use
`--variation limits.json` with up to 4096 bytes of JSON for the
[variation experiment](VARIATION.md). The nominal prediction uses the
signed release angle, the built solids, their material densities and gravity
of 9.81 m/s². It reads no motion traces or fitted support values.

Rotation follows the right-hand rule about world X with Z up. A positive
angle lifts the +Y edge, leaving the −Y edge on the floor. Angles must be
nonzero and smaller than 90° in magnitude. The barriers mark the angles
where the mass centre is directly above each pivot.

| Design                                          | Release | First barrier | Opposite barrier | Model outcome                 |
| ----------------------------------------------- | ------: | ------------: | ---------------: | ----------------------------- |
| Weighted block                                  |     +2° |      +15.255° |          −7.254° | −6.252° in 0.4215 s           |
| Weighted block                                  |     −2° |       −7.254° |         +15.255° | +0.733° in 0.1530 s           |
| Weighted block                                  |     +5° |      +15.255° |          −7.254° | Reaches the opposite barrier  |
| Weighted block                                  |     −8° |       −7.254° |         +15.255° | Starts past the first barrier |
| [Tool organizer](../tool_organizer/design.yaml) |     +2° |      +60.731° |         −63.233° | Unsupported impact            |

Read `prediction.status`. Only `complete` has a signed peak and elapsed time.
`at_or_above_first_barrier` and `at_or_above_opposite_barrier` stop the
calculation at the limit of the restoring arc. Neither establishes a
physical overturn. `loss_of_support` means the predicted normal force
approaching impact is marginal or tensile, so continued floor contact
is unresolved. `no_transfer` means the impact cannot carry rotation
onto the other edge under the assumed sticking law.

## Geometry and dynamics

The [support calculation](../../engine/src/alberti_physics/support.py)
uses TCAD's placed solids and their central moments, including modeled
fasteners. It applies the parallel-axis theorem about the assembly mass
centre. Each half of the example measures 80 × 25 × 250 mm. With illustrative
densities of 1.24 and 7.85 g/cm³ the mass is 4.545 kg and the mass centre
is at Y = +9.090 mm, 125 mm above the floor. The signed Y offsets to the
two pivots are −34.090 and +15.910 mm. The central X moment per unit mass
is 0.00533404 m².

The model needs one unmounted rigid body. The design path checks fixed
connections, rebuilds, interference and agreement with the TCAD mass.
The lower-level `from_solids` API assumes its world-space parts have already
been checked for attachment and overlap. Each extreme of the planar floor
contacts must have straight X edges spanning the mass centre in X. The
calculation uses the TCAD floor tolerance of 0.00001 mm and requires X to
be a principal axis within a relative product-of-inertia tolerance of 10⁻⁶.
It also rotates the solids to each barrier and rejects floor penetration.
This catches low overhangs because each point's clearance divided by
cosine of tilt is linear in the tangent of tilt along that arc.

For positive arm lengths a then b, let h be the centre height and
K = Iₓ/m + h². A release through angle magnitude q raises the centre by
R = a sin(q) − h(1 − cos(q)). At elevation d above the upright centre,
the normal reaction divided by weight is
`(K − 2hR + (4h − 2R)d + 3d²) / (K + a²)`. Its minimum occurs at
`d = max(0, (R − 2h)/3)`. A check only at impact can miss earlier
loss of contact. The next arc has less available rise, so a positive
minimum on the first arc also rules out tension on the return.

If K > ab, angular momentum about the new pivot
gives a retained fraction (K − ab)² / ((K + a²)(K + b²)). Multiply the
rise by this fraction and compare with the opposite barrier rise
√(h² + b²) − h. Below the barrier the [rocking solver](../../engine/src/alberti_physics/rocking.py)
inverts the rise and integrates the two flight times. A separate
[numerical test](../../engine/tests/test_support.py) integrates signed
gravitational torque and checks both directions.

## Negative control on measured swings

Run the same contact extraction on homogeneous boxes built to the published
dimensions of the [limestone specimens](ROCKING.md#attribution).

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_geometry.py --limestone
```

The run starts at the first measured peak. No subsequent motion enters the
prediction. Across the 134 distinct records all nominal boxes returned,
with 0.879° RMS error in the next peak and 78.34 ms in elapsed time.
The measured opposite peak increased in **50** cases. The nominal CAD
model predicted **zero** increases. This control checks what symmetric
drawings alone can tell us. The data do not give individual contact
edge profiles or density maps. The [earlier-motion study](ROCKING.md#estimating-supports-from-earlier-motion)
uses extra information unavailable from those drawings.

## Friction and edge measurements

Use the `tcad_rocking` engineering tool to check a signed release against
a supplied static friction coefficient and propagate measured bounds.
Save this example input to `rocking.json`.

```json
{
  "angle_deg": 2,
  "static_friction": 0.3,
  "positive_edge": { "setback_mm": 0.2, "inward_deformation_mm": 0.1 },
  "uniform_compression_mm": 0.05
}
```

```powershell
tcad tools call tcad_rocking --design workbench/examples/tipping/weighted_block --trusted-build --input rocking.json
```

For MCP, bind a trusted design when starting `tcad tools serve --design … --trusted-build`.
The friction check reports the first phase that requires slip and the angle
magnitude at that transition. A sliding trajectory requires a separate
dynamics calculation. The bounds in `conditional_sticking_variation`
assume sticking throughout. Use measured upper bounds over the relevant load
range for inward edge movement and common vertical compression. Each varied
case uses fixed effective edges. Differential settlement and transient
deformation require a separate contact model.

Compare the weighted block with the shared Rapier solver using its
rectangular contact proxy, CAD mass properties, and a declared pair
friction coefficient.

```powershell
uv run --project workbench/engine --frozen python workbench/examples/tipping/compare_geometry.py --rapier-friction 0.7
```

The proxy returned to about −5.58° in 354 ms at 240 Hz and −5.57° in
352 ms at 480 Hz. The sticking calculation gave −6.25° in 421 ms.
These runs compare two contact models on the same nominal release.

## Sliding and dynamic edge compression

Add the optional `dynamic` object to the same `tcad_rocking` request to
calculate a nominal trajectory with translation, rotation, and changing edge
compression. Supply force per unit indentation, damping, and sliding friction
separately for each edge. The coefficients below illustrate the input format.
Use [contact calibration](contact/README.md) to estimate coefficients
and check force errors on separate trials for each physical interface.

```json
{
  "angle_deg": 2,
  "static_friction": 0.1,
  "dynamic": {
    "negative_edge": { "stiffness_n_m": 200000, "damping_ns_m": 100, "friction": 0.1 },
    "positive_edge": { "stiffness_n_m": 160000, "damping_ns_m": 90, "friction": 0.14 },
    "duration_s": 0.5
  }
}
```

The release starts at rest with the lower edge touching and zero initial
compression. Each effective edge applies a spring and damper with the
combined normal force clipped at zero. Tangential drag approaches the Coulomb sliding force as the contact
speed moves away from zero. Near rest it allows creep, with the transition
scale set by `friction_speed_m_s`. The separate static friction input still
controls the analytical sticking check. The dynamic trace uses the nominal
CAD mass properties and edge positions. Declared geometry variations apply
to the conditional sticking analysis.

Check sensitivity to `max_step_s` and the friction speed scale before
interpreting small slips. The edge model resolves indentation and load
transfer. The trace includes each edge's normal and tangential forces and
accumulated slip distance. The summary records energy dissipated and the
maximum sampled energy-balance residual. An angle or centre-height limit
ends the trace when the body reaches 90° tilt or its centre reaches the floor.
Permanent edge damage, contact patch migration, and distributed material
stresses require a different model.

## Limits

The example assumes a perfect, massless bond along the vertical seam.
The TCAD build stays **incomplete**. Its `support:bond` check cannot
establish restraint at the vertical interface, and the two workshop
manufacturing steps remain unchecked. The JSON preserves the build verdict,
non-passing checks, source digest and material inputs separately from the
prediction.

This is a numerical experiment with a rigid, level floor, sticking edges
and an instantaneous plastic impact. Positive normal force alone cannot
establish sufficient friction. Slip, rebound, edge damage, compliance,
bond strength and out-of-plane rotation remain untested. The example has
no physical measurements. The [limestone recordings](ROCKING.md) concern
different specimens. `engineering_verification` stays false.
