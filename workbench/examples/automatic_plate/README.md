# Automatic structural checks

From the repository root, run a trusted design with the mesh extra installed.

```powershell
Push-Location workbench/engine
uv run --frozen --extra mesh tcad build ../examples/automatic_plate --json
Pop-Location
```

The [design](design.yaml) declares a tension case on the drilled plate.
Both the stress and displacement requirements reference the same case.
The build exports the newly rebuilt piece to a temporary STEP file in
its local axes. The study uses the specified material, restraints and
loads. It does not infer loads from motion or include fasteners or
neighboring parts. Force is distributed by area over every exterior
triangle on the named bounding plane. This fixture is synthetic.

## Reading the evidence

Read the current `build/report.json` and its `verdict`. The legacy
exit code can be zero when verification is incomplete. Look in
`structural_cases.tension` for both trials, selected areas, mesh counts,
geometry hashes, peak stress, maximum displacement magnitude, equilibrium
residuals and the finer mesh's HTML view. Resolve `stress_view` relative to
the build directory. Only use the file referenced by the current report.
The inspector exposes previous outcomes as historical evidence.

Each case runs at the declared mesh size and half that size. The second
mesh must contain more elements. The build compares the two values using
their absolute difference divided by the larger magnitude. Zero against
zero has no difference. The 5% change limit is a screening choice, not a
physical error bound or proof of mesh convergence.

- A limit exceeded on both meshes fails even when the magnitude is uncertain.
- A split decision or a change above 5% leaves the metric unchecked.
- Each case also checks the yield threshold. Reaching it invalidates
  passing linear predictions. Both meshes reaching yield fails the screen.
- Missing geometry, meshing errors or failed equilibrium leave the check
  incomplete. Valid results from an earlier build cannot fill the gap.

The example intentionally retains the original 3 mm mesh request. Its
stress may remain unresolved even while its displacement passes.
Do not loosen limits to make the example pass. Study changes affect
the requirements fingerprint. Changes to the evaluator and meshing
dependencies affect the physics fingerprint.
