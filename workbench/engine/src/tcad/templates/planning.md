## Planning a design

### The one question

Before you choose parts or hand out any geometry, look for a missing answer that would change
the mechanism, its size or what powers it. If there is one, ask the person that one question,
short and in everyday words, and wait:

- "Make me a stand mixer": "What's the thickest thing you want to mix, and how much at once?"
  Cream and a litre of dough need different motors, gears and frames.
- "Make an electric stirrer for 200 ml of water": nothing to ask; they said it. Go on.
- "Make a phone stand": nothing to ask. Simple things stay fast.

Write the question into `design.yaml` as `question:` beside a first `purpose`, and run
`tcad validate .`: the person sees the brief and the question in the model pane while you wait.
Ask one question, never a form; if more is unknown, make a sensible choice and say what you
chose. When they answer, delete `question`, and carry the answer into `purpose`, into each driven
joint's `working` (see `tcad guide motion`), and into the task of every piece it touches.

An open request ("make something cool") gets a working thing, not an ornament: choose something
that does something and say what you chose.

Write the plan into the files before modelling: `purpose` in `design.yaml` (what it is, what does
the work, how big and what load), a `purpose`, a `material`, a `risk` and a `difficulty` in each
piece's `subsystem.yaml`, and the joins in `connections`. A
new design starts with one placeholder piece, `body`: rename or replace it with the real pieces.
Run `tcad validate .`. Settle the overall layout before `tcad plan .` records the targets.

```yaml
purpose: A desk lamp whose head tilts by hand and stays where it is put.
```

### How much is at stake: `risk`

Each piece's `subsystem.yaml` says what happens to a person if it fails:

```yaml
risk: { rating: 10, why: "holds a wheel on a car; if it breaks the car can crash" }
```

- 1 to 3: nothing or a scratch (a box, a desk toy, a cable clip).
- 4 to 6: a bruise, a pinch, a spill, a dropped thing (a shelf bracket, a hot cup holder).
- 7 to 8: a real injury (a ladder part, a bike accessory, a child's ride-on, a heavy load overhead).
- 9 to 10: could maim or kill (anything that holds a wheel, steers or brakes a vehicle, holds a
  person up, or holds weight over a head).

Rate the worst real use, not the hoped-for one: a toy axle a child sits on is a 7. The rating is
how much is at stake, never a judgement that the piece is fine. The build:

- shows `--` for a piece with no `risk`;
- for 7 and up, shows `--` saying its strength is not checked: tell the person it needs a
  real-world test or a professional's view before anyone relies on it, in those words;
- for 9 and up on a printed piece, fails: printed plastic is not for that. Use a bought part made
  for the load (a real axle, a rated bolt), a workshop part, or change the design so a break
  cannot hurt anyone.

### How hard it is to design: `difficulty`

Each piece's `subsystem.yaml` also says how hard it is for an agent to get its geometry right:

```yaml
difficulty: { rating: 3, why: "holds a servo: its screw holes and horn must line up" }
```

- 1: a plain shape: a spacer, a plate with holes, a box.
- 2: a few features that line up with one neighbour: a bracket, a lid, a clip, a knob.
- 3: fits bought parts or several neighbours: a servo mount, a hinge leaf, a housing with bosses.
- 4: precise moving or meshing shapes (gears, threads, cams, snap fits, a living hinge), or a
  shape that is hard to describe (a hand, a face, a curved shell).
- 5: too much to get right in one go. Split it: make it an assembly with `children`, each a
  smaller piece rated on its own, joined by connections. Split again if a child is still a 5.

### Who designs each piece

`tcad plan .` lists which model designs each piece, from its `difficulty` and `risk`:

- the strongest model: difficulty 4 or more, or risk 7 or more;
- a standard model: difficulty 3, or risk 4 to 6;
- a small, fast model: the rest.

Harm only ever moves a piece up. Any piece may go to a stronger model than its list says, never
a weaker one. In each provider: small is Haiku, a mini or a flash model; standard is Sonnet or
the provider's main model; strongest is Opus or the top model with high reasoning effort.
`orchestrator_capabilities` lists the models you can use.

Keep tightly coupled pieces together until the whole layout works. A part count alone cannot tell
you how to divide a mechanism. If delegation is available and useful, give each independent worker
its design and piece folders, role, material, mounting coordinates, mating surfaces, keep-out
volumes, loads, motion and allowed edits. Keep ownership of shared dimensions, design.yaml and
integrated builds with the lead. Use the same provider unless the person requests another.
Review the returned interfaces together, rebuild and check the entire cycle.

**A piece with risk 7 or more stays on the strongest model.** Do it yourself if you are the
strongest model; never give it to a smaller one. If you are a smaller or faster model yourself
(Haiku, a mini, a flash, low reasoning effort), stop before designing that piece and tell the
person to switch this conversation to their strongest model, and why.

### How hard it is to print

The build rates each printed piece from its shape (`make` lines), and the person sees it on a
click:

- 1: prints with no supports. 2: prints with some supports. 3: needs a lot of support: split it
  so each part prints flat, and join the parts (screws, a dovetail, a peg). 4: needs a workshop.
  5: too big for the printer any way up: fails until you split it.
- The printer is 220 x 220 x 250 mm unless `design.yaml` says `printer_bed_mm: [x, y, z]`.
- Split along a line where the parts can be screwed or keyed together, as separate pieces with a
  connection, never as one piece cut in two with nothing holding it. A split piece that carries
  a load keeps its joint away from where it bends most.
