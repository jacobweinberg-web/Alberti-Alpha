# Alberti | What it does and how it works

**The ten-second answer**

Alberti lets you describe a mechanical design to an AI, see the parts it makes, test how they move, and export the result. The AI proposes the design. Our engine measures the geometry and checks the requirements.

**What did you build yourselves?**

We built the system that connects an AI's design decisions to editable CAD, mechanical checks, simulations, revisions and manufacturing files. We use build123d and Open Cascade for solids, Three.js for display, Rapier for rigid-body physics and Gmsh for tetrahedral meshing. Our Python and TypeScript code supplies the engineering rules, integrations, experiments and verification.

**What can I show someone in a minute?**

Open the [tool organizer](examples/tool_organizer/design.yaml). Change one socket diameter without changing the requirement. The engine can reject that socket even if the entire block still fits the size and weight limits. Then show the [robot arm](examples/robot_arm/README.md). Reaching a height briefly and holding a load there are two different tests.

## Designing and editing

| Question                                     | Short answer                                                                                                                                      |
| -------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------- |
| Do you train your own AI?                    | We use existing models through the user's provider. The engineering checks run separately from the model.                                         |
| How does a sentence become CAD?              | The agent writes a design specification, component descriptions and Python geometry. The engine rebuilds them into measurable solids.             |
| Can I edit the result?                       | Yes. Dimensions are parameters in the project. Rebuilding updates the model and reruns the checks.                                                |
| How do you tell the AI which part to change? | Select a part or face in the workbench. We send its identity and design context to the agent. A tagged face can keep its name through a revision. |
| Can the AI change what counts as success?    | We track requirements separately. Changes to accepted objectives are surfaced for review.                                                         |
| Can it improve a failed design?              | It can try a bounded list of parameter values, or test proposed cuts and additions on one piece. It checks each candidate against the targets.    |
| Can I go back?                               | Local version history keeps source snapshots for undo and redo. Rebuild to verify an older design against the current engine.                     |
| Can I reuse an old design?                   | Import a part or a whole assembly. The engine gives duplicate parts distinct names so references stay separate.                                   |
| How do I know what needs attention?          | The results panel shows the verdict, mass, open decisions and check details. The agent can read the same build summary.                           |
| Can I inspect an assembly?                   | Rotate it, spread the pieces apart, hide hardware, select faces and move supported joints.                                                        |

[Design format](README.md#what-a-design-looks-like) / [Objectives](engine/src/tcad/objectives.py) / [Parameter search](engine/src/tcad/completion.py) / [Redesign](engine/src/tcad/redesign.py) / [History](engine/src/tcad/history.py)

## Geometry, assembly and manufacturing

| Question                                        | Short answer                                                                                                                                                                    |
| ----------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| How do you know a hole fits?                    | We measure the modeled bore and compare its diameter, position, depth and remaining material with declared limits. We can also check spacing and shaft clearances.              |
| Does it handle slots?                           | We measure straight, round-ended blind slots with a flat floor in supported orientations.                                                                                       |
| How do you account for manufacturing variation? | For supported fits we combine declared shaft and bore tolerances. Fixed-axis fits can also include alignment errors.                                                            |
| Can a part look right but still be broken?      | Yes. We check that a manufactured piece forms one valid solid. Export also checks the STEP geometry and whether the STL surface closes.                                         |
| How do parts line up?                           | We match mounting faces, hole patterns and placement constraints, then check the actual overlap and contact geometry.                                                           |
| Does it choose screws?                          | It can select standard metric screw lengths and check hole clearance, engagement, nuts, washers and straight insertion paths. Tool access and assembly order still need review. |
| Does it know real components?                   | There are reference models for servos, motors, bearings, batteries, electronics and hardware. Some dimensions still need confirmation.                                          |
| How does it calculate weight?                   | We use solid volume, material density and installed hardware. The engine also calculates the center of mass and rotational inertia.                                             |
| Is it printable?                                | We screen selected dimensions, printer limits and manufacturing risks. Print quality still depends on the process, material and machine.                                        |
| What can I take out of Alberti?                 | STEP for CAD exchange, STL for slicing, GLB for viewing, a parts list, assembly notes and a check report. Keep the source project for parametric edits.                         |

[Measurement](engine/src/tcad/bore.py) / [Parts](engine/src/tcad/parts/) / [Assembly checks](engine/src/tcad/pipeline.py) / [Export](engine/src/tcad/manufacturing.py)

## Motion, physics and engineering

| Question                                          | Short answer                                                                                                                                                                                                                                                  |
| ------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| How do you simulate motion?                       | We turn CAD parts into rigid bodies, give them mass and inertia, and connect them with hinges or sliding joints.                                                                                                                                              |
| What if the AI guesses a physical property?       | The agent gets relevant experiments and a list of inputs to verify. For supported checks we try slower drives, lower friction or higher loads. These hypothetical checks are advisory. Only declared requirements and verification checks determine approval. |
| How do you catch collisions?                      | We test solid overlap at selected positions, including paired joint motion and extra probes between samples. Very short contacts can still escape detection.                                                                                                  |
| How do motors behave under load?                  | We model the relationship between effort and speed, with optional friction, damping, bearing drag and backlash on reversal.                                                                                                                                   |
| Can it tip or drop something?                     | We check static balance and can simulate loose payloads, friction, loss of support and base tilt. Results depend on the collision shapes and surface inputs.                                                                                                  |
| Can the base stay upright while a part falls off? | Yes. We separately check whether a resting load balances over the area touching its support. Slopes and multiple supports need more analysis.                                                                                                                 |
| Does the simulation use every CAD detail?         | We use simpler collision shapes for speed. We sample the CAD surface for missing coverage and include installed fasteners. Small details and cavities can still be misrepresented.                                                                            |
| How do you verify a lift?                         | The engine runs the mechanism at 240 and 480 simulation steps per second. It compares height and requested limits such as tilt, slip, hold time and loss of contact.                                                                                          |
| Can it tell if a part bends or yields?            | We calculate beam behavior and solve static stress and displacement on tetrahedral meshes. Automatic part studies compare two mesh sizes. Loads, materials and restraints must be credible.                                                                   |
| Can it run code inside the machine?               | The computer-box example reserves space and mass for electronics and runs a controller experiment. It does not emulate a complete Raspberry Pi or circuit.                                                                                                    |
| How do you calibrate it?                          | We compare predictions with published motor, friction and bending measurements. We reserve trials for testing. Accuracy on one rig does not establish accuracy on another.                                                                                    |
| How do you catch your own mistakes?               | We generate valid and deliberately faulty designs in pairs, check the outcomes and retain confirmed failures as regression tests.                                                                                                                             |

[Physics](PHYSICS.md) / [Structural example](examples/automatic_plate/README.md) / [Controller](examples/computer_box/README.md) / [Calibration](CALIBRATION.md) / [Regression tests](README.md#adversarial-checks)

## Access and limits

| Question                                           | Short answer                                                                                                                                                                   |
| -------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| How do you avoid using an old result?              | We fingerprint the design and the evaluator. If a saved result is stale, rebuild before using it for an edit or export.                                                        |
| What did you start with?                           | Alberti builds on T3 Code for chat, provider connections and the app shell. The CAD workbench connects those to the engineering engine.                                        |
| Can another AI use it?                             | A local command line runs the workflow. A local MCP server exposes inspection, schemas, calculations and calibration. A public ChatGPT connector is still planned.             |
| Does it run locally?                               | The CAD engine runs locally. Dynamic lift also needs the viewer worker. What leaves the computer depends on the AI provider and optional external services you use.            |
| Can I open designs from strangers?                 | Building a project executes Python. Run only trusted projects.                                                                                                                 |
| What does a pass mean?                             | The declared checks passed under the modeled conditions. Incomplete means evidence is missing. Failed means a check found a problem. A pass cannot certify a physical product. |
| How do I make an agent stop on incomplete results? | Use the strict option `--require-pass` for build, export or structural screening.                                                                                              |
| What's still experimental?                         | Physical accuracy, contact approximations, automatic redesign and controller simulation. We still need physical trials across more materials, motors and assemblies.           |

**Would you build it?**

I'd review the assumptions, inspect the exported geometry and test a prototype. Alberti can catch mistakes before fabrication. Real-world validation still matters.

[Detailed feature inventory](FEATURES.md) / [Engine manual](README.md) / [Release gates](ROADMAP.md#public-alpha-readiness)
