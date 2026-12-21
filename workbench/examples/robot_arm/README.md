# Robot arm

Can the desk arm raise a cup weighing at least 50 g by 40 mm in half a second, then
hold it up for a second? The example limits cup tilt to 5 degrees, base tilt to 2 degrees
and total modeled mass to 200 g. These are example engineering targets.

## Run the comparison

Install workspace dependencies with `vp i` in the repository root. From `workbench/engine` run

```sh
uv run python ../examples/robot_arm/redesign.py
```

This creates a fresh temporary directory, prints its location and writes `comparison.json`.
Each candidate has its own source files, `build/report.json` and `build/model.glb`. The
original stays untouched. Inspect a candidate with `uv run tcad view <candidate-folder>`.
The viewer plays a repeating cycle. Use the report for the separate hold trial.

The example runs at most five builds with no paid model calls. It pins the initial
requirements and physics hashes, checks for an underpowered shoulder, then tries a stronger drive.
If the hold still fails it tries a vertical slide and rigid elbow. While the cycle
misses the target it tries faster hypothetical drives at the same stall force. Only a full pass
selects a candidate. Missing hold evidence stops the comparison. This is a fixed
set of design changes for this arm. None of them reaches a full pass today, so the
script records every attempt, selects nothing and exits 1.

See [hardware comparison](HARDWARE.md) for recording and checking a physical release.

## Read the evidence

The engine rebuilds the geometry and measures the cup centre of mass from rest in
two separate headless runs. Each requirement row records the protocol, step rate,
steps run, model hash and solver (Rapier and Node versions and settings) that the
worker reported. The runs used Rapier 0.12.0 at 240 steps per second. The cup weighs 52.62 g.

- `REQ-LIFT` uses the viewer drive cycle. It checks the maximum rise by 0.5 s.
- `REQ-HOLD` commands the drives toward their upper limits and holds them there.
  It checks the minimum rise at every sample from 0.5 through 1.5 s inclusive and
  both maximum tilts over the entire run. Tilt measures rotation of the initial
  vertical, so the cup must start upright. Fractional hold windows round outward.

The following table records the primary 240 Hz run. The report also checks
480 Hz and withholds disputed results.

| Candidate                     | Cycle peak | Minimum held rise | Cup tilt | Base tilt | Verdict |
| ----------------------------- | ---------: | ----------------: | -------: | --------: | ------- |
| 59 N mm shoulder, free elbow  |    0.00 mm |         -61.08 mm |   59.91° |     0.46° | Failed  |
| 176 N mm shoulder, free elbow |   94.84 mm |         -56.12 mm |  178.72° |    60.02° | Failed  |
| 2 N slide, 110 mm/s           |   34.88 mm |          34.91 mm |    0.02° |     0.01° | Failed  |
| 2 N slide, 140 mm/s           |   37.81 mm |          44.33 mm |    0.02° |     0.01° | Failed  |

The original shoulder needs about 76.7 N mm to hold still, or 115 N mm with the
1.5 margin. The stronger drive clears the static check. The free elbow swings
and the base tips during hold. The [coupled hinge settings](../../PHYSICS.md#coupled-hinge-integration)
give a cycle peak of 94.84 mm at 240 Hz and 95.32 mm at 480 Hz with
eight constraint passes. Both clear the height target and fail the hold.
Peak height varies by 0.58 mm across the complete resolution grid.
This agreement depends on the motor and the modeled controller. At
150 N mm the six height probes span 0.94 mm. Including 960 Hz widens
that spread to 1.02 mm, just outside the 1 mm tolerance. At 147 N mm
the six probes alone span 6.13 mm. Do not use this run alone to size a motor.

The shoulder uses separate collision shapes for its foot and cheek.
The forearm separates the bar from the cup pad. This removes the two
startup exclusions caused by the original convex envelopes. Each hinge
constraint represents its flush bearing interface. The 1 mm hubs still
contribute to CAD mass and inertia but cannot collide with other objects.
Shoulder screw holes remain filled in the collision shapes. See
[compound collision shapes](../../PHYSICS.md#compound-collision-shapes).

The slide keeps the original starting height
and extends the upright 50 mm. Its modeled total mass is 157.51 g.

Linear drive v1 assumes effort falls linearly to zero at the listed unloaded speed.
The 140 mm/s cycle reverses before the cup clears 40 mm, while the hold command
continues upward. The minimum held rise differs between rates (44.33 mm and
45.39 mm). That exceeds the 1 mm tolerance, so this comparison stops before
trying the 160 mm/s candidate. The cup only rests
on the forearm, and without the elbow hinge the forearm only rests on the upper arm.
The simulation holds pieces that rest as if fixed, so the build leaves an open question
naming them. A candidate that screws the cup and forearm in place, with geometry for it,
would be needed before this comparison can select anything.

The slide is an ideal guide with an estimated drive curve. The geometry lacks a physical carriage,
actuator, fasteners for the rigid elbow and cup restraint. Drive mass, sliding of the base,
liquid behavior, strength and actual loaded performance need separate checks. A standalone
Python installation without the viewer workspace and TypeScript-capable Node reports the
simulation as unchecked. Hold trials also require a free-standing base, finite drive travel
and payloads modeled as pieces instead of separate joint loads. Any simulated design needs
its hinge stops short of half a turn either way, or a hinge that turns freely.
