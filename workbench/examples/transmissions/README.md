# Belt, chain and lead screw drives

Start with an example in the Design Library. The inputs are illustrative.
Use **Simulate → Play**, reverse the drive and stop it to restore the manual pose.

| Example                                   | What to look for                                                                                                                                                               |
| ----------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| [Belt drive](../belt_drive/design.yaml)   | The belt follows both pulley grooves. A marker follows the pitch path. The 24 mm pulley turns at 60 rpm under load and the 48 mm pulley turns at 30 rpm in the same direction. |
| [Chain drive](../chain_drive/design.yaml) | Follow the pink link around the 16- and 32-tooth sprockets. The 48 links reverse together. Stop restores the selectable path proxy.                                            |
| [Lead screw](../lead_screw/design.yaml)   | The guided nut travels 40 mm along the screw. A right-handed screw rotates in the negative direction to raise the nut. The 4 mm lead gives 16 mm/s at 240 rpm without load.    |

## Try a different size

From the repository root, run the following with an unused output directory.
Omit `--out` for a calculation without CAD generation.

```sh
tcad transmission workbench/examples/transmissions/belt.json --out my_belt
tcad build my_belt
tcad transmission workbench/examples/transmissions/chain.json --out my_chain
tcad build my_chain
tcad transmission workbench/examples/transmissions/lead_screw.json --out my_stage
tcad build my_stage
```

Start with [belt.json](belt.json), [chain.json](chain.json) or
[lead_screw.json](lead_screw.json). Regenerate geometry after changing its
dimensions. In a generated design, edit the drive ratings under
`transmission.drive` in `design.yaml`. Set efficiency as a fraction. Enter
the motor's unloaded speed and stall torque separately. For an output hinge
on a belt or chain drive, add the coaxial hinge to the mounted layout, set
`coupling: {joint: your_hinge_id}` under `transmission` and set `load_n_mm`
to zero. The mechanism supplies the load. A lead screw always drives its slide.

## Review by sight and by calculation

Inspect the model from above and the side before playing it. Watch a full
cycle and reversal. Verify that fixed parts stay put, the load is supported,
and motion, contact and end stops agree with the design intent. Investigate
unexpected gaps, clipping, floating parts or drops even if every listed check
passes. A visual review cannot establish strength or safe operation.

- **Belt** uses open routing and pitch diameters. Supply `pretension_n` per
  span, `friction_coefficient` and `allowable_tension_n` to screen grip and
  tension at stall. The [pitch path](https://www.tec-science.com/mechanical-power-transmission/belt-drive/calculation-of-the-belt-length/)
  assumes straight spans. The [traction calculation](https://www.tec-science.com/mechanical-power-transmission/belt-drive/power-transmission-of-a-belt-drive/)
  neglects centrifugal effects. Playback assumes no slip even if a check fails.
- **Chain** uses tooth counts for speed and mean advance per revolution.
  The [Renold sizing approximation](https://www.renold.com/upload/renoldswitzerland/roller_chain_designer_guide.pdf#page=13)
  suggests an even number of pitches and an adjusted spacing. Confirm fit and
  take-up. Animated links follow a smooth path. They do not solve discrete
  roller impacts, slack or tension. A mean pull above `allowable_tension_n`
  fails, while a lower pull leaves peak tension open.
- **Lead screw** uses one start, 2 to 16 turns and a smooth nut bore.
  Use `hand` of `left` or `right`. Lost motion is axial in mm.
  The [forward thrust estimate](https://www.thomsonlinear.com/downloads/screws/Lead_Screws_cten.pdf#page=49)
  uses torque, lead and efficiency. Enter `allowable_thrust_n` to screen
  the stall thrust. The preview assumes a speed-regulated motor that brakes
  while lowering, bounded by its stall effort. It does not verify self-locking,
  unpowered behavior, buckling, guides or thread strength.

All three checks leave physical verification incomplete.
