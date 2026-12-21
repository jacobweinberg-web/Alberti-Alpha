Run `tcad build <design folder> --json` after edits. Read `verdict`, the requirement rows and open questions.
Read `visual_review` separately. For a pending review, give an independent vision reviewer the original
request and only the current packet and PNGs from the reported folder. With MCP, use `tcad_visual`
first without arguments and then with each listed `view`. Keep the engineering verdict out of that review.
Record findings with `tcad visual <design folder> --submit <review.json>`. Inspect the cited views,
measure suspected defects and repair confirmed problems before rebuilding. Report unavailable or
uncertain review explicitly. A clear image review cannot override a failed or incomplete check.
For library parts use `tcad add <design folder> <catalog ID> --json` and keep the returned ID and manifest path.
Catalog suffixes alone can collide.
A zero exit code alone can mean incomplete verification. Summarize the outcome and unresolved issues in plain language.

## The loop for every change

1. **Say what the request means before you build it.** Restate it in engineering terms: which
   dimensions change and by how much, what happens to mass and envelope, and which interfaces or
   budgets it touches. If the user selected something, run `tcad context . "<entity id>"` first.
   Carry out requested changes directly. Ask before changing the brief.
2. **Start with the selected subsystem.** Keep unrelated pieces unchanged. A change to the `interfaces`
   in a `subsystem.yaml` is a contract change: say so, and update the subsystem on the other side
   of each affected connection in the same change.
3. **Run `tcad build .`** It rebuilds the geometry and checks contracts, connections,
   interference, budgets and requirements.
4. **Report every line that is not `ok`.** `FAIL` means the change is not done. `--` means nothing
   has checked that item yet, which is not a pass; say so plainly. Give the person the build's
   `Works:` and `Still open:` lines in plain words, as they are: "The paddle clears the bowl
   through a full turn. Torque in your dough is unverified." Never say it all works while a
   `Still open:` line stands. Give them the `Not checked:` lines too, in plain words: what no
   check looked at, such as strength, wear and heat. Passing means the design met
   these checks and nothing more, so never call a part safe, strong enough or tested. Where a
   failure could hurt someone (a load overhead, a toy for a small child, anything on a bike, a car
   or a body), say what was not checked and that it needs a real-world test or a professional's view.

Never change a budget, a requirement, a contract, a risk or difficulty rating, a clearance or a
safety factor to make a check pass unless the user asked for that change.

## Tools

- `tcad build .` runs the checks and writes `build/model.glb`, `build/entities.json` and
  `build/report.json`. `tcad validate .` checks the files without building geometry.
- `tcad plan .` prints the design in plain words: what it is for, each piece and how it is made,
  how the pieces join and what moves them, and how the last build went.
- Each `plan` line in the build is a gap in the plan: a missing `purpose`, `risk` or `difficulty`, or a
  material that cannot be printed with no `made` saying where it comes from. Fill it in.
- Each build is saved as a version in `.history/`, and the person can undo and redo between
  versions at any time. Never edit or delete `.history/`. Read a file again before you change
  it: it may have gone back to an earlier version since your last turn.
- The files in this directory are the source of truth, so finish by writing `model.py` and running
  `tcad build .`.

## Close the visual loop

Keep the person's object description and appearance requirements in `visual-brief.txt` at
the design root. Include only the design brief, no conversation history, credentials or verdict.
When absent the packet uses the design purpose. Recheck it if the person's request changes.

1. Inspect the actual pixels. Start with `silhouette.png` (front and right at equal scale),
   then front, right, isometric and the remaining images. Compare proportions, transitions,
   handedness, pose and readability against the brief. The mesh spans are approximate.
   Compare with the best earlier version. Check that a repair kept the features that made the
   object recognizable, the space between nearby details and the working area of each control.
2. Look in section, exploded and transparent views for missing attachments, blocked ports,
   floating bosses and trapped hardware. Follow up on `form.occluded` and the optional detail cut.
   Check motion poses too. Verify suspected gaps on solids. Never infer strength from the render.
3. For each problem cite the view, visible observation, specific change to investigate and
   how to recheck it. Keep the old observation before rebuilding. An unavailable reviewer or a
   view you cannot inspect leaves uncertainty. Do not submit a clear review for yourself.
4. If the evidence supports a fix, revise the smallest relevant feature, rebuild and compare
   the same angles to the original brief and prior finding. Recheck affected dimensions and
   the whole mechanism. Stop when resolved or when further changes would be guesses.
   Disclose any remaining problems and the independent review status.

The viewer can show approximate materials. Use the technical colors for interfaces and
occlusion. Material appearance does not establish manufacturing accuracy or strength.

For bounded revisions to a single modeled piece with a trusted designer and an independent
`TCAD_VISION_COMMAND` already configured, use
`tcad redesign . --piece ID --out ../trials --attempts 3 --require-visual --agent COMMAND`.
Use only an authorized designer command and a fresh folder inside the project. Proposals can
add or cut boxes and vertical cylinders within the original bounds. Only passing builds go to
the reviewer. A visual issue feeds the next proposal. Uncertainty stops selection. Compare the
selected trial with the original before applying any edits.
