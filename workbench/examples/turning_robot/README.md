# Pip the turning desk robot

Build [the design](design.yaml), open **Simulate** and press **Play**.
Watch the face turn to one stop, pause and turn to the other. Measure
the turn relative to the base. The whole robot stands loose on the desk,
so the base can twist when the head reaches a stop.
The [robot benchmark](../../engine/benchmarks/README.md#turning-robot) replays
the exported model with the hand turns applied, removed and reversed.

## Assembly

1. Print the base and head separately in PLA. The head needs considerable
   support. Check the slicer preview for support against the face, between
   the fingers and under the hook lips. Remove it and clean the bearing,
   shoulder, slot and post before checking the fit.
2. Put the base flat with the curved slot at the back. Face the smile
   toward you and align the little key behind the post with the middle
   of the slot.
3. Press down evenly on the head shell, keeping the post upright and
   leaving the antenna unloaded. The tapered hooks must flex inward
   through the bore and spring out below the ledge. Stop if they bind.
4. Look into the recess underneath. Check that **both** lips have opened
   behind the ledge and the head sits on the shoulder. Turn gently to each
   stop. Carry the robot by the base.

## Fit and travel

The closed assembly measures 71.4 × 58 × 79.3 mm. The Ø12 mm journal
runs in a Ø12.8 mm bore with 0.4 mm nominal radial clearance. The shoulder
carries the head's weight. The hook lips sit 0.4 mm below the keeper ledge
and overlap it by 0.8 mm radially. The 10° key runs in a 130° slot,
allowing 60° either way even with the hooks engaged.

The CAD retention check looks for stops within 0.6 mm in both axial
directions at sampled angles. To check the diameters separately, section
both pieces horizontally at assembled Z = 23 mm. The standard build
leaves the post and through-bore requirements unchecked.

## Playback assumptions

The free hinge has no motor. The example applies +6 N mm about world Z
from 0 to 0.4 s and −6 N mm from 0.5 to 1 s. These synthetic hand turns
correspond to a 0.2 N tangential effort at 30 mm radius. Dry resistance
of 2 N mm and zero viscous damping are illustrative. Mass and inertia
assume solid PLA at 1.24 g/cm³.

Convex sectors keep the bearing, slot and keeper recess open in playback.
Their chords reduce local clearance. The rigid hinge itself constrains
axial motion, so playback cannot prove capture. A print trial is still
needed to check support removal, tolerances, insertion force, finger
bending and recovery, tilt, strength and wear.
