# Paired CAD generation trials

Use [the same four briefs](design_trials.json) with two versions of the design workflow.
These are bounded tasks for a robot head and base, a mixer control, an enclosure and a drum.
They do not evaluate a complete robot, mixer or lifting machine.

1. Freeze each version of the runtime instructions, CLI and guides before the trial.
   Run both with the same model, reasoning effort, checklist, tool access and build limit.
   Give the model only its assigned brief and workflow. Keep the scorer and other solutions out
   of its context. Use fresh contexts in the same order, or randomize and record the order.
2. Save each result as `<run>/<robot|mixer|enclosure|winch>/design.yaml` with its sources.
   Count all `tcad build` invocations, including validation failures. Record any concept
   previews, repairs and access failures separately. Keep unfinished results in the sample.
3. Use one engine checkout to score both sets. Only score trusted local designs.
   This command runs each design's Python code. Choose new output folders outside the inputs.
   From `workbench/engine` with the engine installed, run

   ```sh
   python benchmarks/design_trials.py /path/to/first --out /path/to/first-scores
   python benchmarks/design_trials.py /path/to/second --out /path/to/second-scores
   ```

4. Compare `scores.json` and confirm matching `physics_sha256` for each pair.
   The score includes the normal engineering verdict and separate fixed probes.
   The exit code covers only the probes and scorer errors. Zero does not approve a design.
   Read the original build logs too. A later engine can change a verdict.
5. Randomize the A/B order within each pair. Provide only the original brief and matching
   technical views to an independent reviewer. Compare readability of the silhouette, requested
   details, access and visible assembly concerns. Allow ties. Record reasons before unblinding.
   Never count an aesthetic vote as engineering evidence or a posed view as a dynamic test.
   Repeat with fresh samples before drawing conclusions about a model or workflow.

The probes check named connected solids, bounding dimensions, selected points on both sides of
feature boundaries and a few sections. Envelope and axis comparisons allow 0.00001 mm for CAD
kernel noise. Boundary probes typically sit 0.02 mm from the requested surface. These are CAD
discrimination distances only. They say nothing about manufacturing tolerances.

The knob references the skirt axis, independently of the asymmetric pointer. The enclosure
uses its exterior center and underside. The winch test samples the barrel, bore, flange edges
and inner contours on six planes. Recesses can add contours. Counts alone cannot demonstrate
through paths.

## Turning robot

With the viewer dependencies installed and Node available, try [Pip](../../examples/turning_robot/README.md)
from `workbench/engine`. Choose an unused output directory.

```sh
python benchmarks/design_trials.py ../examples/turning_robot --case robot --out /path/to/robot-scores
```

Read `scores.json` alongside `robot/report.json`. A pass applies only to this benchmark.
The ordinary build may still be incomplete. Keep the brief, viewer and worker hashes with
each result when comparing runs. Earlier versions of the brief did not require applied loads.

- **Fit and retention.** The placed solids must have a Ø12 post facing a larger bore.
  The probe checks complete circular sections at two heights within a common band,
  then samples material and clearance at 12 angles. Inspect `robot/neck-section.png`
  and the underside for the load path. The engine must report a clear sweep and both
  axial pulls blocked within 0.6 mm per direction at the sampled angles. At ±60° the
  solids must clear each other. At ±60.25° they must interfere above the same 0.001 mm³
  threshold. A simulated hinge alone can conceal both a missing keeper and a missing stop.
- **Motion.** Use the specified solid PLA density, dry resistance and hand torques as
  synthetic inputs. The exported model must play in the viewer solver without excluded
  contacts. Reconstruct head yaw relative to the base from each pair of world transforms.
  Require +60° within 1° throughout the 0.4–0.5 s pause and −60° within 1° at 1 s.
  Reverse both pulses and require the opposite sequence. With no input the neck must
  stay within 0.1° of rest and receive zero work.
- **Consistency.** The base may twist. Its pivot must stay within 1 mm of its start,
  tilt within 1° and the two anchor positions within 0.1 mm. Allow 0.1° for limit
  overshoot and joint readout error. Compare reported positive work with the sum of
  positive torque × head rotation increments in world coordinates. The allowance is
  the work of 6 N mm over 1°. Repeat with at least twice the integration rate and
  require relative yaw to agree within 1° at every shared sample. These are benchmark
  tolerances for a desk demonstration. They do not establish manufacturing accuracy.

`robot/torque.json` contains the samples, including both bodies' transforms.
`robot/turn-*.png` shows the authored run at the indicated milliseconds.
Review the actual shapes and assembly instructions separately. Samples can miss thin
obstructions. Printed fit, snap recovery, strength, wear and real friction need physical tests.

## Robot repair challenge

From `workbench/engine`, use the same engine and viewer setup as above. Choose a fresh folder
outside the checkout. Only run trusted local code. Both commands execute the design's Python.

```sh
python benchmarks/robot_repair.py prepare /path/to/trial
```

Give a fresh coding agent the following task, the trial directory and access to the installed
tools. Keep the working example, scorer source and other attempts out of its context.

> Read `brief.md`, inspect `before/comparison.json`, `before/report.json` and the views, and
> diagnose why this robot can turn in playback yet fail the brief. Edit the geometry in
> `candidate/` only. Preserve the manifests, saved objectives and 0.4 mm radial clearance.
> Explain the failure, your changes and how to assemble the result. Run the verification
> command below with a new output folder per attempt. Cite measurements before and after,
> report remaining limitations and count all attempts.

```sh
python benchmarks/robot_repair.py verify /path/to/trial --out /path/to/trial/attempt-1
```

Preparation saves the broken starting design in `before/source/` with its score and views
in `before/`. Keep that folder unchanged. The verifier rebuilds the candidate in
isolation, compares the brief, objectives, engine, viewer and worker identities, and checks
that every robot probe passes without losing a previously passing engine check. Read
`attempt-1/comparison.json` alongside the two reports. Exit 0 means benchmark recovery,
1 means an unresolved repair and 2 means the comparison could not be made.

Compare the overlap volumes at both limits and just beyond them. The separate 0.61 mm lift
measurement is one pose at zero turn. Inspect the whole withdrawal path even if this
pose shows zero overlap. The original pull screen can report `not_checked` for
curved surfaces. Recovery requires a positive capture result across the sampled angles.
The ordinary engineering verdict can still be incomplete. Review the face, assembly
instructions and feasibility separately.
