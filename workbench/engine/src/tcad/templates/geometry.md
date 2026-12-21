## Geometry source rules

- `model.py` defines `build()`, which returns a `tcad.Model` with `part` set. Keep dimensions as
  named constants at the top of the file.
- Name faces with `model.tag("name", faces)` on the line that creates them. A tag is the stable ID
  the user clicks on and the contract refers to, written `<subsystem>/face:<tag>`.
- Keep existing tag names when you regenerate a subsystem. Renaming or dropping a tag breaks every
  selection, comment and interface that points at it; `tcad build` reports IDs that disappeared.
- Geometry is in the subsystem's own frame, Z up. Model each piece the right way up: `put` rests
  it on its lowest face.
- `build()` runs in its own Python process, in the design folder, with no API keys or tokens in
  its environment. Open files relative to the design folder. A build whose design code runs
  longer than 5 minutes is stopped and fails.

## Pick a construction from the sections

Draw the side and end profiles in the same coordinates first. Decide what carries load and where
a finger, shaft, tool or fastener must pass. Mark the key datums and keep-out volumes. Build the
largest readable silhouette, then transitions, functional cuts and a repeated detail. Inspect
front, side and sections before rounding edges. Keep edges at mating faces sharp unless specified.

These build123d fragments produce solids in millimetres. Use the relevant fragment inside
`build()`, assign its result to the model and tag the final mating faces. Derive dimensions
from named design parameters. Keep the target dimensions independent of the measured shape.

### Turned profiles

For a flanged hub, draw half of its axial section and revolve it once. Here X is radius and
Z is height. The inner line keeps a 6 mm through hole. `align=None` preserves the axis.

```python
from build123d import Axis, Plane, Polygon, revolve
section = Plane.XZ * Polygon((3, 0), (15, 0), (15, 3), (10, 3), (8, 12), (3, 12), align=None)
hub = revolve(section, axis=Axis.Z)
```

### Changing cross sections

Loft an enclosure or a transition between ordered sketches. Use matching edge counts and
orientation to avoid twists. Hollow with a second controlled loft through the open end.
Check wall thickness at corners as well as flats. A reversed taper can trap a tool.

```python
from build123d import Plane, RectangleRounded, loft
lower = Plane.XY * RectangleRounded(48, 32, 5)
upper = Plane.XY.offset(14) * RectangleRounded(40, 30, 6)
cover = loft([lower, upper])
```

### Curved members

Sweep a closed section normal to a smooth path. Keep the bend radius larger than the
section radius. Here the path starts along +Y and the profile lies on XZ.

```python
from build123d import CenterArc, Circle, Plane, Pos, sweep
path = CenterArc((0, 0), 18, 0, 90)
section = Pos(18, 0, 0) * (Plane.XZ * Circle(2))
handle = sweep(section, path=path)
```

Locate repeated features by pitch or angular spacing about a named datum. Make through cutters
extend past both exit faces. Make blind cuts stop at an explicit floor. Bolt heads, counterbores,
strain relief and removal paths need room too. For a shell, examine a section through its
thinnest feature. For cosmetic work, choose a coherent radius family and a visible hierarchy
of volumes. A shadow line, an inset or a contrasting lip can express where parts separate.

Select faces by geometry, normal, radius and position. Guard optional attributes before doing
arithmetic, for example `f.radius is not None and abs(f.radius - radius) < 1e-5`.
Check how many matched before tagging. For an asymmetric knob, use the rotation axis of the
skirt to locate its socket. A projecting pointer can move the bounding box center.
After booleans or fillets, select again. Avoid coincident slivers or zero-area bridges. Check
that the part is valid, has positive volume and exactly one solid. Change one key dimension
in a disposable copy and check the interfaces again. Restore the requested size for delivery.
