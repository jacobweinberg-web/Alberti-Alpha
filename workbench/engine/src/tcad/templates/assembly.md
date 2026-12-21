## Putting pieces together

Join pieces with `connections` in `design.yaml` and leave `placement` out: `tcad build` moves each
piece into place. To set one piece on another, write:

```yaml
connections:
  - id: lamp_on_desk
    put: lamp
    onto: desk
```

The lamp's lowest face then rests on the desk's top face, centred. To use another face, write
`<subsystem>/face:<tag>` or the face ID the user selected.
`offset_mm: [x, y, z]` slides the piece along that face, in the `onto` piece's axes, and
`turn_deg` turns it about the face. A bolted joint names two `mechanical_mount` interfaces as `a`
and `b`, and the holes line up.

- A piece inside another (`children`) is placed the same way within its parent, and moves with it.
- One thing places a piece. To move a piece somewhere else, replace the connection or
  `placement` that places it now; a second one is only checked, not followed.
- The first piece in the list that nothing places stays at the origin.
- Write a `placement` only for a piece that no connection places. It is kept exactly, and the
  connection checks still judge it.
- `tcad add . <folder>` copies in a piece, or a whole other design as one piece. Then connect it.
- `tcad context . <piece>` shows where its position came from, and the joints that move it with
  what holding each one takes.

### Bought parts: `tcad parts`

`tcad parts` lists the library: servos, motors, bearings, magnets, boards, batteries and switches,
each with its real size, mounting holes and numbers from its datasheet. `tcad add . servo/sg90`
copies one in as a piece, marked bought. Then:

- Connect it like any piece: its mounting holes are an interface (see its `subsystem.yaml`), so a
  bracket's matching holes and a `fasten` line bolt it on, and its shaft is a round face a hinge
  can turn `about`.
- Drive a joint with it by name, `drive: { part: <its piece id> }`: the torque or force and the
  speed come from the part. Never write a motor's numbers by hand when the library has it.
- A servo turns something only through its horn. Add the horn made for it (`servo/sg90_horn`,
  `servo/mg996r_horn`), bolt the horn's `hub` to the servo's `output` with its centre screw, and
  put the hinge on that connection; then bolt the arm to the horn's `arms`:

  ```yaml
  - id: tilt
    a: mg996r.output
    b: mg996r_horn.hub
    fasten: { screw: M3 } # the centre screw; M2 on an SG90
    hinge: { about: mg996r/face:shaft, range_deg: [0, 65], drive: { part: mg996r } }
  - { id: arm_on_horn, a: mg996r_horn.arms, b: arm.horn, fasten: { screw: M2 } }
  ```

  The arm needs matching holes and a clearance hole over the centre screw's head. The build's
  `attachment` check fails until the whole path is there: a hinge line, or an arm touching the
  shaft, carries no turn and holds nothing on.

- Never edit a library part's numbers or shape: it is what you buy. Change the piece that holds
  it, or pick a bigger part.
- When the library has nothing that fits, say so, model the part from its datasheet with `made:
  buy`, and write in `purpose` where the numbers came from.

### Screws, nuts and washers

A bolted joint can say what holds it together, and the build puts one screw in every hole:

```yaml
- id: bracket_on_plate
  a: plate.top_mount
  b: bracket.foot_mount
  fasten: { screw: M3x12, nut: true }
```

- `screw` is M2, M2.5, M3, M4 or M5 with a standard length (`M3x12`), or the size alone (`M3`) to
  get the shortest standard length that is long enough; the check line says which it picked.
- The heads go on the `b` side; `head_on: a` turns the screws round. `nut: true` puts a nut on
  the far side. Without a nut the screw cuts its own thread in the far piece, so make those holes
  pilot holes narrower than the screw (2.5 mm for M3). `washers: true` adds a washer under the
  head and the nut.
- Holes a screw passes through need its diameter plus 0.2 mm at least (3.2 mm for M3; 3.4 mm is
  usual).
- `fasten:<id>` fails when the screw is too short (with a nut it has to reach through the nut;
  without, 1.5 times its diameter into the far piece), when a hole is too narrow for it, or when a
  head, nut or washer runs into something. Tell the user which screws to buy: the build prints a
  `Hardware:` line.
- Fasteners are steel and count in the mass of the `a` piece.

## Adding a subsystem

Create a directory named after its ID with `subsystem.yaml` and `model.py`, add the ID to
`subsystems` in `design.yaml` (or to `children` in its parent), and connect it to what it sits on.
Declare an interface only for a bolted joint. The only interface type so far is
`mechanical_mount`: a flat mating face plus a bolt pattern, with hole centres given in the
subsystem's own frame.
