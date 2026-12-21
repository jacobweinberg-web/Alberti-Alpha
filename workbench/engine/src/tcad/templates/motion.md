Before modeling a moving assembly, trace the load from each part to the support. For each
joint, name what moves, what carries the load, what stops overtravel and what prevents
separation during use, handling and lifting. Try pulling the assembly apart in both directions
at the start, middle and ends of travel. Show how the keeper goes on after the moving part
is inserted, and how the keeper itself stays put. Check access, running clearance and wear.
Respect intentional lift-off designs. Otherwise provide a physical stop and verify it.
If playback fails, inspect the named parts, pose and collision shapes. Preserve real contacts.
Check the moving envelope in the assembled pose. A single convex hull can fill an empty bearing
or socket. When needed, define `collision_parts()` beside `build()` returning a list of 1 to 24
solids in the same frame. Each becomes a convex hull. Preserve real bores, keepers and contact
surfaces. Compare the simplified shapes to the solid, then inspect playback again.
For a gear reduction start with `tcad gears --help`. For a belt, chain or lead screw use
`tcad transmission --help`. Pitch geometry alone does not establish load capacity.

## Making a piece move

Give the connection that places a piece one joint: a `hinge` turns it about a line, a `slide`
moves it along one.

```yaml
- id: lid_on_box
  put: lid/face:underside
  onto: box/face:rim
  hinge: { about: box/face:hinge_pin, axis: [-1, 0, 0], range_deg: [0, 110] }
- id: drawer_in_box
  put: drawer/face:bottom
  onto: box/face:bay_floor
  slide: { axis: [0, -1, 0], range_mm: [0, 30] }
```

- Set the range from what moves the piece, and say what you assumed: a servo's travel, the stops
  of a piece moved by hand, or `range_deg: [0, 360]` for one that spins freely, like a wheel or a
  fan on a plain motor. The range defines permitted travel.
- Position 0 is the pose the connection builds, and the range must include it. Model the piece in
  that pose (lid shut, drawer in): the exports, mass and envelope are taken there.
- A hinge turns about the centre line of a round face (`about`, such as a pin), or about the line
  through `at_mm` along `axis`. Positive turns counter-clockwise with `axis` pointing at you.
  Directions and points are in the still piece's frame (`onto`, or `a` for a bolted joint).
- A bore locates a pin. A shoulder supports it in one direction. Neither a deeper blind hole
  nor `hold` stops a straight pull out. Simulated hinges constrain that motion automatically.
  For a captive hinge model opposing stops, such as a shoulder and a removable retaining ring.
  Set `max_axial_play_mm` inside `hinge` to the design's allowed travel in each direction
  from its seated pose. Read `hinge_retention:<id>` separately from motion. It checks straight
  pulls at sampled angles with the other joints fixed. Verify installation, tilt, tolerances
  and stop strength separately. Report what remains unverified.
- What moves is the piece, its children, and everything placed onto it, so a joint can ride on
  another joint. Each joint is checked with every other one at 0.
- `motion:<id>` steps the joint through its range and fails at the first position where something
  hits, naming both pieces. Touching is not hitting. Something thinner than one step can slip
  through unseen.
- `print_gap:<id>` fails when moving and still pieces come closer than `clearance_mm` (default 0.3)
  anywhere in the range, too tight to print in place. Faces that rest on each other at 0 are not a
  gap, and where pieces touch while moving it says to print them separately. It cannot tell a face
  sliding flat on another from a pin with no clearance: both just touch.

Say what moves a joint with a `drive`, and what it carries with a `load`:

```yaml
- id: lid_on_box
  put: lid/face:underside
  onto: box/face:rim
  hinge:
    about: box/face:hinge_pin
    axis: [-1, 0, 0]
    range_deg: [0, 110]
    drive: { name: SG90 micro servo, torque_n_mm: 176, speed_deg_s: 600 }
    load: { mass_g: 20, at_mm: [0, -10, 3] }
```

- A hinge's drive gives `torque_n_mm` and turns at `speed_deg_s` or `speed_rpm`. A slide's gives
  `force_n` and moves at `speed_mm_s`. Every value is optional. Hobby servos are sold in kg cm:
  1 kg cm is 98 N mm.
- `name` is the motor you chose or assumed. Tell the user which one, and where its numbers came from.
- A drive needs a command to move under power. A joint with no drive and a `hold` other
  than `free` stays where it is. A free joint responds to gravity, contacts and applied loads.
  A balanced vertical hinge can stay still on Play. Apply a declared torque to test its response.
- A description such as `hold: dry friction` locks a passive joint during playback. For a
  frictional joint that should respond to applied loads, use `hold: free` and the measured
  `friction_n_mm` and `damping_n_mm_s_per_rad` for a hinge or `friction_n` and
  `damping_n_s_per_mm` for a slide. Disclose missing data. Never invent a lock to fix playback.
  Check `visual_review.playback`. Only `sampled` supplies simulation frames. A motion sweep
  alone says nothing about the force needed to move the part.
- A piece moved by hand needs no drive, but it needs a `hold` that says what keeps it where it is
  left, in plain words: `hold: lock pin through the column`, `hold: detent at each end`,
  `hold: its own weight on the stop`, or `hold: free` for one that should fall or swing, like a
  cup holder that hangs level.
- `load` is a mass at a point in the moving piece's own frame: what sits on a lid, what an arm lifts.
- `drive:<id>` works out what it takes to hold everything that moves, load included, against
  gravity (down the design's Z axis) at the worst position in the range. It fails when the drive
  gives less than `safety_factor` (default 1.5) times that. With no drive and no `hold` it fails,
  with the number: pick a motor from it, or say what holds the piece. A `hold` other than `free`
  shows `--`, because nothing checks a lock or a detent: model it as a real piece and tell the
  person it needs testing.
- It counts holding only. Friction, speeding up and slowing down, and anything pushing on the piece
  are left out, so pick a drive with room to spare.
- A drive that does work beyond holding (stirring, cutting, rolling, pumping, winding) also
  needs `working`: what it works against, in the person's words, how fast, the torque (or force)
  that takes, and where that number comes from:

  ```yaml
  hinge:
    about: motor/face:shaft
    range_deg: [0, 360]
    drive: { part: motor }
    working:
      against: "500 g of cookie dough"
      speed_rpm: 60
      torque_n_mm: 120
      basis: "estimate from a hand mixer's paddle; measure with a torque gauge in the bowl"
  ```

  Leave `torque_n_mm` out when you cannot estimate it, and say in `basis` what measurement would
  find it. Set `measured: true` only for a number from a test of the real thing. The `work` check
  compares it with the drive: it fails when the motor is too slow, or gives less even at stall.
  A library motor's `torque_n_mm` is its stall (or holding) torque, which no motor can run at, so
  unless the part also gives `rated_torque_n_mm` and the number is measured, the motor choice is
  provisional: say so. A joint that turns all the way round with a drive and no `working` shows
  `--` until it has one. A library motor with a built-in gearbox (`gearbox_ratio`) turns its shaft
  through it: put what it drives straight on that shaft, and count no extra reduction.

- `tcad plan` explains each drive: the motor, its gearbox, what it turns and how directly, what
  it must do, and whether the choice is still provisional. Show the person that part.
- Play starts passive. Gravity and contact can move unlocked parts. A motor rating alone
  supplies no command. For a position servo bind a modeled computer to a named rated joint
  in design.yaml, for example
  `simulation_controller: {version: 1, box: computer, joint: pointer_turn, ticks: 180, states: [{target: 30, when: after_ticks, value: 180, next: 0}]}`.
  Targets are degrees or mm. The logical connection holds the last target after the program.
- To simulate a hand push add `simulation_forces: [{piece: pointer, force_n: [0, 0.01, 0], start_s: 0.3, duration_s: 0.15}]`.
  Use world axes (Z up). Add `point_mm` in assembled rest coordinates for a point
  that follows the part. Otherwise the load acts at its center of mass. For pure torque
  use `simulation_torques` with `torque_n_mm` instead of `force_n` and omit the point.
  State the basis for loads. Confirm the lift row says `execution: configured`.
  Treat its ideal benchmark as a diagnostic. A benchmark alone leaves approval
  open. Preserve operating settings across redesigns unless the user changes
  the experiment. Supply sources for density, loads and power when available.
- For multiple servos use `simulation_controllers` instead of the singular key, one
  program per distinct joint. To sense another joint, add
  `sensor: {joint: pointer_turn, measurement: velocity}` to an `at_least` or `at_most`
  state. Choose `position` (deg or mm) or signed `velocity` (deg/s or mm/s).
  These are ideal 60 Hz readings. Commands take effect on the next step.
- Use `sensor: {measurement: contact, piece: weight, other: computer}` for a normal
  contact impulse during the tick or `sensor: {measurement: limit, joint: pointer_turn, side: high, margin: 5}`
  for a position switch in degrees or mm. Test `at_least` 1 or `at_most` 0.
- With known ratings, set `simulation_power.max_current_a` and
  `simulation_power.actuators` with one `joint`, `idle_current_a` and `stall_current_a`
  entry per controller. Otherwise leave current unknown. Inspect the controller
  trace for limiting and overload. Current is an effort-based estimate.
- For known battery data, supply `simulation_power.battery` with `full_voltage_v`,
  `empty_voltage_v`, `internal_resistance_ohm`, `capacity_ah`, `initial_soc` (0 to 1)
  and `cutoff_v`. Add `rated_voltage_v` to each actuator. Optional actuator
  `thermal` needs `ambient_c`, `initial_c`, `winding_resistance_ohm`,
  `thermal_capacity_j_per_c`, `thermal_resistance_c_per_w` and `shutdown_c`.
  Omit unknown blocks. Report data sources, supply cutoff and individual
  thermal trips. Never present synthetic inputs as hardware validation.
