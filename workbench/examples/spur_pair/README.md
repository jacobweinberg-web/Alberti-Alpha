# Build and reverse a gear train

Start with the [spur pair](design.yaml) to see why a motor rated at 120 rpm
with no load turns the output at only 30 rpm in this example. Run any of these
commands from the repository root, then open the corresponding example folder
in the workbench. Choose **Simulate → Play**. Try **Reverse** while running
to switch the driving flank, then **Stop** to restore the starting pose.

```sh
tcad build workbench/examples/spur_pair
tcad build workbench/examples/compound_train
tcad build workbench/examples/planetary_train
```

All three examples use a **hypothetical** linear motor with 120 rpm no-load
speed, 30 N mm stall torque and 90% overall transmission efficiency. Each load
uses half the available output torque at stall. The motor therefore settles
near 60 rpm under load. Negative speed means rotation opposite the input.

| Layout                                      | What moves                                                                                            | Resisting load | Expected steady output | Total output play |
| ------------------------------------------- | ----------------------------------------------------------------------------------------------------- | -------------: | ---------------------: | ----------------: |
| [Spur pair](design.yaml)                    | 18 teeth drive 36 on shafts 27 mm apart                                                               |        27 N mm |                −30 rpm |            0.318° |
| [Compound](../compound_train/design.yaml)   | Two 18-to-36 stages share a middle shaft                                                              |        54 N mm |                +15 rpm |            0.477° |
| [Planetary](../planetary_train/design.yaml) | A 24-tooth sun drives three 24-tooth planets inside a fixed 72-tooth ring. The carrier is the output. |        54 N mm |                +15 rpm |            0.239° |

Each build should report **incomplete**. The contact and drive checks can
pass while the loaded revolution requirement remains unverified. These examples
supply no tooth strength ratings. To inspect the files outside the workbench,
export a review package to a new folder with
`tcad export workbench/examples/spur_pair --out pair-review`.

## Drive a mechanism

Open a mounted example, build it and choose **Simulate → Play**. Use **Reverse**
at a stop. **Stop** restores the manual starting pose. These results use the
same hypothetical motor and a 2:1 reduction.

| Example                                 | Assumed drag | Expected motion before reaching a stop    |
| --------------------------------------- | ------------ | ----------------------------------------- |
| [Swing arm](../geared_arm/design.yaml)  | 9 N mm       | About 300°/s between −70° and +70°        |
| [Rack](../geared_rack/design.yaml)      | 1 N          | About 75.4 mm/s between −14 mm and +14 mm |
| [Flywheel](../geared_wheel/design.yaml) | 27 N mm      | Continuous rotation at 30 rpm             |

Add a coupling under `gear_train` in a generated pair, compound or planetary
design. Give the design a `mounted` description. Set `drive.load_n_mm` to
zero because the moving mechanism supplies the load. Use exactly one output
connection, with no independent drive, lock or lumped load. Model attached
mass as solids. For a hinge, use `coupling: {joint: swing}` with the connection
ID of a hinge coaxial with the output shaft. For a horizontal slide, use the
[fixed rack example](../geared_rack/design.yaml). The old smooth sliding bar
has no verifiable tooth contact and cannot drive a slide.

The stationary toothed rack sits below the 36-tooth wheel. The carriage
and both gears translate together along X. The wheel rotates one radian per
18 mm in the opposite direction. Both meshes contribute to lost motion.
The build checks the CAD solids at both stops and mid-stroke, including
both loaded flanks after backlash. It rejects interference, loss of contact
and axles that miss their bores before enabling the drive.

The two M5x16 axle bolts seat flush in the bridge. The example's
`min_axle_engagement_mm: 4.6` is the design target for each 5 mm thick gear.
The remaining 0.4 mm keeps the tips clear of the plate. The nominal thread
envelope does not model preload, thread retention or bearing life.

Rapier uses the simulated slide position and backlash to move the gears.
The carriage and its axles ignore the two stationary gear collider proxies.
Other stops remain active. An isolated unsupported rack can fall in the
preview. Loaded tooth forces, lateral fastening and guide bearings remain
unverified. Coupled playback cannot earn a scored lift pass.

## Calculate one operating point

```sh
tcad gears --driver 18 --driven 36 --module-mm 1 --face-mm 5 --bore-mm 5 --backlash-mm 0.1 --rpm 60 --torque-n-mm 15 --efficiency 0.9
```

Here `--rpm` and `--torque-n-mm` describe the input shaft **at the same instant**.
The 2:1 reduction gives −30 rpm and 27 N mm of output torque magnitude.
Omitting `--efficiency` gives the ideal 30 N mm. The calculation accepts the
operating point you supply. Using no-load speed and stall torque together here
would claim torque the example motor cannot deliver at that speed.

## Generate editable layouts with a motor

Use a new output folder for each command. Build the one you want to preview.

```sh
tcad gears --kind pair --driver 18 --driven 36 --module-mm 1 --face-mm 5 --bore-mm 5 --backlash-mm 0.1 --no-load-rpm 120 --stall-n-mm 30 --load-n-mm 27 --efficiency 0.9 --out my-pair
tcad gears --kind compound --driver 18 --driven 36 --pinion 18 --output 36 --module-mm 1 --face-mm 5 --bore-mm 5 --backlash-mm 0.1 --no-load-rpm 120 --stall-n-mm 30 --load-n-mm 54 --efficiency 0.9 --out my-compound
tcad gears --kind planetary --driver 24 --driven 24 --planets 3 --module-mm 1 --face-mm 5 --bore-mm 5 --backlash-mm 0.1 --no-load-rpm 120 --stall-n-mm 30 --load-n-mm 54 --efficiency 0.9 --out my-planetary
tcad build my-pair
```

Supply all three drive flags together. They populate `gear_train.drive` in
`design.yaml`. The CLI's top-level `output_rpm` and torque still describe the
separate operating point, which defaults to zero. Use the viewer for motion.
Change `load_n_mm` in the generated design and rebuild. For the pair, 54 N mm
is the stall boundary. At or above that load, the drive check fails because
there is no torque margin for rotation.

For a planetary layout, `--driver` means the sun and `--driven` means one
planet. Ring teeth equal sun teeth plus twice the planet teeth. The generator
checks planet spacing and simultaneous tooth alignment. To change tooth counts,
module or the initial input pose (`--angle-deg`), regenerate the layout so the
part sources, shaft positions and declared train stay in sync.

## Read the contact and bending evidence

Open `build/report.json` and find `gears.meshes`. Each mesh has a `contact`
and a `bending` result. The standard profiles use 20° pressure angles and
no profile shift. The specified backlash is the total tangential gap per mesh
at the pitch circle, split equally between the two teeth.

- **Contact** checks the usable involute path, tip clearance and flank
  interference over one repeating tooth pitch. The spur pair's contact ratio
  is about 1.61. A ratio below one leaves part of the cycle without engagement.
  A positive gap at rest can still lead to interference during take-up. The
  sampled margins describe ideal profiles. They cannot certify the clearances
  of a manufactured part.
- **Bending** estimates static tooth stress as `Ft / (b × m × Y)` in MPa.
  `Ft` is the tangential pitch force in N, `b` the face width in mm, `m` the
  module in mm and `Y` the dimensionless module-based Lewis factor. If a source
  gives the circular-pitch factor `y`, use `Y = π × y`. Check both members.
  The calculation uses full stall torque scaled through each stage, with no
  credit for losses or sharing load between planets.

To supply ratings, add `--bending ratings.json` to a generation command that
includes drive inputs and `--out`, then build the generated design. The JSON
object uses the mesh names printed under `meshes` by `tcad gears`.

| Layout    | Keys                                                               |
| --------- | ------------------------------------------------------------------ |
| Pair      | `pinion_wheel`                                                     |
| Compound  | `driver_driven`, `pinion_output`                                   |
| Planetary | `sun_planet_1`, `planet_1_ring`, repeated for each numbered planet |

Each key maps to an object with the following fields. Missing mesh data leaves
that mesh's bending check unverified. Only supply values you can substantiate.

| Fields                                         | Required basis                                                                                                                              |
| ---------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| `driver_form_factor`, `driven_form_factor`     | Positive Lewis factors for the actual tooth count and root profile of each member. Use an internal gear source for the ring.                |
| `driver_allowable_mpa`, `driven_allowable_mpa` | Positive allowable bending stresses for the material, process and service conditions. Density alone supplies no rating.                     |
| `safety_factor`                                | Required minimum ratio of allowable stress to calculated stress, at least 1.                                                                |
| `basis`                                        | Nonempty text identifying the factor tables, material data and conditions used. The engine records this text without verifying the sources. |

See [RoyMech's Lewis equation and factor conventions](https://www.roymech.co.uk/Useful_Tables/Drive/Gears.html),
[SDP/SI's contact-ratio geometry](https://sdp-si.com/D805/D805_PDFS/sections/technical.pdf#page=33)
and [KHK's internal gear interference conditions](https://d2t1xqejof9utc.cloudfront.net/files/227482/gear_guide1.pdf?1634738312=#page=20).
These references explain the methods. They supply no material ratings for the examples.

## What the preview assumes

The preview uses CAD-derived shaft inertia, including the planets' orbital
contribution, a linear motor torque-speed curve and a constant opposing load.
It groups the input and driven inertias across one combined backlash gap,
initially centered. On reversal, the input takes up the gap before torque
transfers through the other flank. A single efficiency applies to the train.

The viewer uses constrained shaft ratios and requires a matching layout with
no other joints. It does not resolve individual tooth impacts, shaft or bearing
deflection, manufacturing errors, pitting, fatigue life or wear. A successful
preview and a passing static bending check cannot establish safe operation.
