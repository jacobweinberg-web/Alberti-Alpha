# Shared drive lift and crank

Build [this design](design.yaml), open **Simulate** and press **Play**.
Watch the attached steel block rise through the guide window and count the
turns of the crank. At the 24 mm upper travel limit both outputs should
stop. Press **Reverse** to lower the block and run the crank backward.

The 18-tooth motor pinion turns a 36-tooth gear on the right-hand lead
screw. Each clockwise screw revolution raises the platform 8 mm. On the
other branch, an open belt joins 12 and 24 mm pitch diameters. The crank
turns counterclockwise at the same speed magnitude as the screw. Six motor
turns move the platform through the full stroke and turn the crank three
times. With rigid transmission paths, neither branch can keep moving
independently at a stop.

## Predictions before contact with either stop

The carrier and steel block have a combined CAD mass of 45.651 g. At
9.81 m/s² the ideal screw needs 0.44784 N × 8 mm / (2π) = 0.5702 N·mm
to raise them. The crank hinge resists motion with 0.8 N·mm. The block is
rigidly attached, so its weight is already included in the slide load.

| Direction |                        Resisting torque at motor | Input speed |  Lift speed |
| --------- | -----------------------------------------------: | ----------: | ----------: |
| Raise     |         (0.8 + 0.5702) / (2 × 0.9) = 0.7612 N·mm |  117.72 rpm |  +7.85 mm/s |
| Lower     | 0.8 / (2 × 0.9) − 0.5702 × 0.9 / 2 = 0.1879 N·mm | −164.63 rpm | −10.98 mm/s |

These steady speeds use the illustrative 180 rpm, 2.2 N·mm linear motor
and 90% efficiency on each path. Gravity assists descent, returning power
through the gear pair. Startup and reversal take finite time.

## Replay a jam and a repair

From the repository root with viewer dependencies installed, run the built
model through the same preview solver used in Simulate.

```sh
tcad build workbench/examples/network_mechanism
node workbench/examples/network_mechanism/replay.mjs workbench/examples/network_mechanism
```

Pass additional built design directories to compare revisions. The script
checks that each GLB matches its report and that the requirements hashes
agree. Rebuild after source edits. It drives forward for 4 seconds and
reverses for 3 seconds without resetting the simulation. Each phase records
its own elapsed time. The trace includes the first stalled tick and 20
samples per second. It counts full turns from consecutive handle poses
and compares the payload displacement with 8 mm per turn.

For a controlled fault, work on separate copies of the example.

1. Keep one unmodified control. In the second copy, add
   `Pos(-4.5, 0, 19.5) * Box(6, 27, 6)` to the list in
   [guide/model.py](guide/model.py). Unpack the seventh item as `web`
   and union it into `model.part` so the CAD solid and collision shapes agree.
   The web underside at 40.5 mm meets the weight top at 31 mm after
   9.5 mm of travel, or 1.1875 crank turns. Expect the motion check to fail.
2. Make a third copy with the same brace shifted out of the payload path
   using `Pos(-0.9, 0, 19.5) * Box(4.8, 27, 6)`. It should clear the
   weight by 1.6 mm and the carrier by 1.5 mm at full lift.
3. Repeat with an aluminium block of identical geometry by changing the
   material name and density in the weight subsystem to aluminium and
   2.70 g/cm³. Rebuild each variant, including the failed design.

Both loads should stop against the faulty guide, then reverse together
with the crank. The control and corrected versions should reach 24 mm
and three turns. A stopped motor alone cannot distinguish an obstruction
from normal arrival. Compare the position, stopped parts and reaction
cause. The replay is diagnostic and leaves the build verdict unchanged.

## Closed-loop travel control

The original example leaves the motor commanded at a stop. To try
feedback, copy the example and add `travel_control` alongside `couplings`
in the existing `shaft_network` in `design.yaml`. Rebuild the copy.

```yaml
shaft_network:
  travel_control:
    joint: lift
    endpoint_tolerance_mm: 0.01
    min_progress_mm: 0.1
    window_ticks: 6
```

These example settings require 0.1 mm of progress in six 60 Hz ticks
(100 ms). In **Simulate**, check the last reading and input torque at
cutoff. The clear lift should reach 24 mm, switch off and allow reversal.
With the brace in the way, expect a stop near 9.5 mm, a **No progress**
message and a locked-out reverse command. Use **Stop** then **Play** to
reset after a fault. A slow mechanism can also miss the deadline.

To lose one encoder sample at 0.5 s, run the following on a clear copy.

```sh
node workbench/examples/network_mechanism/replay.mjs --drop-encoder path/to/built-copy
```

Expect `feedback_lost` at tick 30. Check `powered_after_cutoff` is false
and the return request is blocked. The load may still move with the motor
off. Compare revisions with identical control settings in each replay.
These thresholds are illustrative. The [control model](../../PHYSICS.md#closed-loop-travel-control)
leaves the hardware response unverified.

## Limits

The slide imposes the lead and guides the platform. A cylindrical collision
envelope covers the screw and the carrier has a smooth clearance bore.
Thread seating, self-locking, belt traction, loaded gear contact, bearing
forces, retention and safe lifting capacity are unverified. The upper
limit is a joint constraint. The geometry includes a lower rest only.
The motor and hinge resistance are example values without calibration.
