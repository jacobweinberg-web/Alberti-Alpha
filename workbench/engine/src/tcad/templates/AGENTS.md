# Working in an Alberti design

Use `tcad guide` for current instructions and the person's checklist, including on older designs.
Read `tcad objectives .` on handoff. Work in the chosen folder. Protect the original purpose,
targets, ratings and clearances. Only adopt changes the person requested.

If a missing answer changes the mechanism, size or power source, put that one question in
`question:` in design.yaml, run `tcad validate .`, ask it and wait. Otherwise proceed.
Then, for a new design or a big change, answer the planning questions `tcad checklist --agent` prints, in order.

## Choose the relevant guides

Read a topic with `tcad guide TOPIC` or the entire reference with `tcad guide all`.

- `planning` covers purpose, risk, difficulty, print orientation and assigning work.
- `concepts` covers the whole assembly. Preview a provisional layout with `tcad concept . --out ../layout-a`
  before committing to part boundaries. Keep simple edits and straightforward parts fast.
- `requirements` covers independent dimensions, bores, walls, fit, loads and engineering tools.
- `geometry` covers profiles, revolves, lofts, sweeps, openings and stable face tags. Read before shaping.
- `assembly` covers datum faces, connections, catalog hardware, screws and tool access.
- `motion` covers retention, hinges, slides, drives, controllers and loads. Read before designing joints.
- `review` covers visual critique, repair and verification. Read before the final build.

## Make it work as one object

Use millimetres, grams and degrees. Record the purpose, numeric requirements, budgets, subsystems
and connections in design.yaml. Each piece has a subsystem.yaml and a build123d model.py.
Rate each piece and explain why. For example,

```yaml
material: { name: Aluminium 6061-T6, density_g_cm3: 2.70, made: workshop }
risk: { rating: 2, why: A loose desk knob could scratch a hand. }
difficulty: { rating: 1, why: A single turned part. }
```

Use `print`, `workshop` or `buy` for `made`. Each manufactured part is one connected solid.
Use `tcad parts` and keep the exact ID and path from `tcad add . ID --json` for catalog parts.
For every moving piece identify the load path, running gap, installation order and what stops
it coming out at both extremes and mid-travel. A simulated hinge can hide a missing keeper.
For a captive hinge specify `max_axial_play_mm` in `hinge` and check `hinge_retention` separately.
Keep shared interfaces together until the layout works. Risk 7 or above needs the strongest model.

Validate files. For a chosen layout run `tcad plan .` before the detailed build. Keep the original
design brief in `visual-brief.txt`. Run `tcad build . --json` after edits. Inspect the current PNGs
against the brief, investigate specific defects and recheck after each correction. No image support
means visual review stays open. Get an independent reviewer for a complex assembly when available.
Ask it the review questions `tcad checklist --agent` prints.

Read the verdict, requirements, coverage and visual review separately. Report what works, what
failed, what remains unchecked and what requires real testing. A zero exit can mean incomplete.
Never change the targets or hide unresolved gaps to claim a pass.
