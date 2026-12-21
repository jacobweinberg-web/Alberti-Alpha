# Choose a whole layout

Use this for a new assembly or a redesign with a genuine choice of mechanism. For a simple part
or a local dimension change, go straight to the relevant guide.

1. Write the brief once. List fixed dimensions, work to be done, load, travel and appearance.
   Distinguish measured inputs, user choices and your assumptions. Include at least one measurable
   requirement or budget. Read `tcad objectives .` before revising a design.
2. Compare two plausible arrangements when the choice matters. For a turning neck, for example,
   compare a stationary post with an accessible top cap to an axle fitted from below. Trace the
   load back to the base, how the keeper is installed, pull directions and tool access.
   Name one distinctive feature to preserve as the mechanism evolves. Check that someone can
   recognize the intended object and read its controls from the normal viewing angle.
3. Model the entire outline at low detail. Name common planes, axes, clearances and interface
   dimensions once. Include the largest moving envelopes, wall thickness, stops, mounting
   hardware and access spaces. Use real connections. Keep separate moving solids separate.
4. From the trusted draft run `tcad concept . --out ../layout-a`. This runs the model code on a
   temporary copy and saves views, a mesh when available and comparison.json outside the design.
   Use a fresh output folder inside the project for each option. If the design fills the project,
   work on a new draft in a subfolder so both stay inside. Keep the same targets for each option.
   Store competing sources in separate draft folders when useful. Do not replace the person's saved
   design to try an alternative. A preview does not publish a build or save an objective baseline.
5. Compare the silhouettes front and side, occupied space in section, assembly order, checks and
   remaining uncertainties. Reject an arrangement if its contacts cannot exist, even if it looks
   better. Select one with a reason. If the request ends at exploration, stop here.
6. Transfer the chosen source into the intended design. Preserve existing tags and objectives.
   Run `tcad validate .` and `tcad plan .`. Assign only independent work with shared dimensions
   settled. Detail, build and inspect the assembled object again. Preview images are provisional.
