---
name: alberti-cad
description: Build, inspect, diagnose and repair editable mechanical CAD with Alberti's tcad CLI or its local MCP tools. Use for Alberti designs, build123d mechanisms with design.yaml, inspection reports and STEP or STL exports.
---

# Alberti CAD

Use the selected project. A design root contains `design.yaml`, with each piece in a subfolder.
Only run trusted sources. Building, simulation benchmarks and exporting execute local Python.

## Choose the available interface

- With shell access, start with `tcad guide`. For a new design run `tcad init <new-folder>`.
  Use `tcad guide geometry` for editable solids, `assembly` for connections, `motion` for
  moving parts and `review` for revision checks. Use the installed engine's syntax.
- With a bound MCP server, call `tcad_inspect` to check the project and saved results.
  Check that inputs still match. Use `tcad_visual` first for the packet, then with a listed
  `view` for the image. Use `tcad_parts` for hardware and `tcad_design_schema` for valid fields.
  Inspection alone cannot edit or rebuild. If limited to inspection, give a specific diagnosis
  and identify the missing build evidence.

## Make and check a change

Work from the design folder. Read `tcad objectives .` and any reference report before editing.
Keep the original targets, joint travel, materials, loads and clearances unless the user changes
them. If the user selected a face, resolve its ID with `tcad context . "<id>"`. Prefer a local
geometry change that preserves interfaces. Keep previous versions and original test inputs.

1. Run `tcad validate .` and `tcad build . --json`. For a repair, pass
   `--expect-requirements <reference requirements_sha256>` when the brief is unchanged.
   Read the verdict, failed checks, unchecked requirements and retention findings. A zero
   exit may still mean incomplete verification.
2. Inspect the current images in the reported visual review folder. Trace support through
   the actual solids. Test what prevents withdrawal and overtravel at both ends and midstroke.
   A solver can keep an unsupported joint together. Confirm movement relative to its parent
   under the requested loads. Distinguish a posed view from simulated motion.
3. For a failure, reproduce it, identify the responsible feature, edit the trusted source
   and rerun the same checks. Compare against the original passing checks and inspect the
   revised shape. Keep iterating while the evidence supports a specific correction.
   Flag uncertain fit or missing test inputs instead of tuning assumptions to force a pass.
4. For a requested export use `tcad export . --out <fresh-folder>`. Failures block export.
   Identify a review-only package as such. Return the files, what changed, measurements,
   remaining unknowns and physical tests needed. Never infer safety from a simulation.
