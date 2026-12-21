# Geared slider crank

Build [the design](design.yaml), open **Simulate** and press **Play**.
Follow the pin on the large gear. Its arm pulls the crosshead toward the
gear and pushes it back out along the guide. The connecting rod should
rock about its two pins throughout the stroke. Press **Reverse** during
the return stroke to change which way the motor turns.

## What to expect

The 18-tooth pinion drives a 36-tooth wheel. Two positive input turns
produce one clockwise crank turn and one complete in-and-out cycle.
The crank radius is 14 mm and the rod measures 56 mm between pin centres.
The slider pin starts at x = 70 mm. For crank angle θ, the pin lies at
`x = 14 cos(θ) + sqrt(56² − (14 sin(θ))²)` in millimetres. The slide
readout is x − 70 mm.

| Input turns | Crank angle | Slide travel | Rod angle from +X |
| ----------: | ----------: | -----------: | ----------------: |
|           0 |          0° |         0 mm |                0° |
|         0.5 |        −90° |   −15.778 mm |          +14.478° |
|           1 |       −180° |       −28 mm |                0° |
|         1.5 |       −270° |   −15.778 mm |          −14.478° |
|           2 |       −360° |         0 mm |                0° |

The slider pauses at each end while the crank continues to turn. The
slider's resistance also changes the motor load. At a quarter crank turn,
the slide moves 14 mm per crank radian. Its 0.12 N dry friction contributes
1.68 N mm at the crank. Adding 0.2 N mm at the hinge gives about 1.04 N mm
at the motor through the 2:1 reduction and 90% efficiency, before damping
and inertia. At either dead centre the slider contributes zero instantaneous
friction torque. The motor, efficiency and resistance values are illustrative.

## Checking a complete cycle

Look for `cycle_collision` in the build checks. The build follows both
motor turns with the crank, rod and slider moving together. It should
pass on this example. The declared gear mesh is excluded. If you add an
obstruction, `gears.cycle.collision` in `build/report.json` identifies
the parts, overlap volume and motor angle. Divide that angle by −2 for
the crank angle in the table. Independent motion and print-gap checks
remain unchecked because moving either joint alone disconnects the rod.

## Physical limits

The 4 mm pins pass through 4.9 mm eyes. The slider is 14.4 mm wide in a
15.2 mm channel. The ideal linkage keeps both pin centres aligned and the
slider centred, so these gaps do not create backlash or rattle in playback.
The mechanism assumes rigid shaft connections and a fixed horizontal base.
The guide and pins are open at the top. Retainers, shaft locking, mounting
hardware and motor attachment are omitted. Check retention, running fits,
strength and loaded gear contact before considering a physical build.
