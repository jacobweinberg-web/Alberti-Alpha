# Mesh a STEP part and inspect stress

From the repository root in PowerShell, run this once per fresh output directory.
The example script creates a drilled plate. For your own part, skip generation
and replace the STEP path and study. Gmsh is included in development installs
and available with the optional `mesh` extra.

```powershell
Push-Location workbench/engine
uv run --frozen tcad structures --schema step-solid
$folder = New-Item -ItemType Directory -Path "../lab/plate-$(New-Guid)"
Push-Location $folder
uv run --project ../../engine --frozen python ../../examples/step_solid/generate.py
uv run --project ../../engine --frozen --extra mesh tcad structures ../../examples/step_solid/study.json --step plate.step --html stress.html | Set-Content -Encoding utf8 result.json
if ($LASTEXITCODE -eq 0) { Invoke-Item ./stress.html }
Pop-Location
Pop-Location
```

Drag to rotate, scroll to zoom and select a surface triangle to inspect
its owning element. Switch off the mesh to inspect the color field.
Deformation amplification changes the displayed geometry only. The global
peak can belong to an interior element. The HTML is self-contained and
requires a new filename.

## Study assumptions

The example clamps the entire minimum X face and pulls the maximum X
face with 2,000 N. Nominal end stress is 10 MPa. The hole disturbs that
uniform stress field. This example has no hardware measurements.

Choose x_min, x_max, y_min, y_max, z_min or z_max. These select **all**
exterior triangles on the specified bounding plane, including disjoint
patches. Check the selected areas in the result. A load is a total force
vector in global axes distributed by triangle area, not a pressure or
a force per node. For curved or partial boundaries supply an
[explicit mesh](../solid_block/README.md) and nodal conditions instead.

The isolated Gmsh worker accepts one solid up to 64 MiB. It has a
90-second timeout, a 5,000-node and 25,000-element limit, and a 1%
volume discrepancy limit. The result contains STEP and study hashes,
mesh metadata and a reusable `mesh_study` with the resolved node IDs.
Compare several `size_mm` values and inspect peak location and displacement.
Passing equilibrium and volume checks does not establish stress accuracy.
The analysis assumes small displacement and homogeneous isotropic linear
elasticity. Avoid interpreting singular clamp stresses as material failure.
No contact, assembly constraints or plastic flow are simulated.
