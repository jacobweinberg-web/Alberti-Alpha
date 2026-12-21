# Supply a 3D solid study

For automatic meshing, see the [STEP plate study](../step_solid/README.md).
Append `--html stress.html` to save a new interactive report.

A model, mesh generator or human can provide a JSON study. From the
repository root, use the installed engine to discover the format and run
the included synthetic tension test.

```powershell
Push-Location workbench/engine
uv run --frozen tcad structures --schema solid
uv run --frozen tcad structures ../examples/solid_block/study.json
Pop-Location
```

The input is data only. Do not insert scripts into a study. Use
`--schema cantilever` for the separate analytical and beam-element study.

## What to supply

- Supply one connected volume mesh with 4 to 5,000 distinct XYZ nodes in
  millimetres and at most 25,000 linear tetrahedra. Indices start at zero.
  Adjacent elements must share faces through common node IDs. Either winding
  is accepted. A triangle surface or STEP file alone is insufficient.
- Specify one isotropic material. Use MPa for Young's modulus and yield
  strength. The Poisson ratio must be greater than -1 and below 0.49.
- Each support restrains the listed axes at its nodes. Each load gives
  a total XYZ force in newtons, shared equally among the nodes in that group.
  Loads on common nodes add. Use tributary area weights for surface traction.
- State where geometry, material, loads and supports came from. Identify
  inferred values explicitly as assumptions. These labels are user supplied.
- Optionally enter independent signed displacement references at free degrees
  of freedom. Each specifies a node, axis, expected value in mm, positive
  absolute tolerance in mm, source, and kind (analytical, measured, simulated
  or assumed). Keep the original evidence. A model's own prediction is
  not a measurement.

## Check the result

The [generator](generate.py) splits a 40 by 10 by 10 mm block into
24 tetrahedra. Its 1,000 N end load over 100 square mm gives 10 MPa.
The expected extension is 0.002 mm. Supports allow transverse contraction.
For the returned nodal reactions the X sum should be -1,000 N.
Displacements and reactions follow node order. Stress components in MPa
and von Mises values follow element order. The input digest identifies
the exact JSON bytes.

Exit 0 means numerical equilibrium and any supplied displacement checks
are within tolerance. Exit 1 records disagreement. Exit 2 rejects invalid
input or a failed solve. Inspect the yield screen separately. A prediction
at or above yield exceeds the linear model's intended range. No result
constitutes engineering verification.

This sparse solver is for small, static, small-strain studies. It checks
connectivity, shared faces, element quality and conditioning. It cannot
prove that the mesh reproduces a CAD solid, detect all intersections,
or establish that the boundary conditions are realistic. Repeat on finer
meshes before interpreting local stresses. Linear tetrahedra can be too
stiff in bending. Contacts, assemblies, plastic flow, large deformations
and thermal effects are outside this solver.
