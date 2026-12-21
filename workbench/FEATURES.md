# TCAD feature registry

[Quick answers to common questions about Alberti](QUICK_ANSWERS.md)

**Alberti source alpha 0.1.0-alpha.1**

Start here before proposing work. This index and its four linked tables are the current inventory. [Roadmap](ROADMAP.md#public-alpha-readiness) owns the release decision. [Release notes](DEVELOPMENT_LOG.md) describe the source snapshot. [Workbench manual](README.md) explains how to use the tools.

**The [solo walkthrough](ROADMAP.md#public-alpha-readiness) passed on 20 December.** In a fresh Windows web profile, a face selection reached Codex, a failed edit blocked export and a correction allowed review export. Undo and redo restored the right revisions. Ease of use for newcomers remains unmeasured.

## Find an existing capability

| Area                                          | Look here first                                   | Common source of repeated work                                                                                                                                                          |
| --------------------------------------------- | ------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| CAD, parts, export, electronics               | [Mechanical design](inventory/MECHANICAL.md)      | A local parts catalog exists. STEP and STL export are available from the CLI. 3MF remains absent. The computer box runs a controller experiment.                                        |
| Physics, structural studies, calibration      | [Simulation](inventory/SIMULATION.md)             | Playback and lift verification share the solver. A demonstration, numerical check and measured trial establish different things.                                                        |
| Planning, model tools, redesign               | [Agents and tools](inventory/AGENTS_AND_TOOLS.md) | The planning checklist, provider instructions, shell commands and data-only MCP server have different responsibilities. A scripted adapter test does not establish provider competence. |
| Interface, onboarding, feedback, distribution | [Product and delivery](inventory/PRODUCT.md)      | The inherited T3 clients already have onboarding, recovery and feedback infrastructure. Verify the destination and identity of the release before adding another service.               |

## Status vocabulary

Each row rates only its named behavior. A component and a full user journey can have different ratings. Row counts do not measure percentage ready for release.

| Status       | Evidence required                                                                                      |
| ------------ | ------------------------------------------------------------------------------------------------------ |
| Complete     | Integrated behavior exercised successfully in its stated scope.                                        |
| Implemented  | Working path found in source. Relevant integration or user verification still outstanding.             |
| Partial      | An identified part of the intended capability is absent or limited.                                    |
| Experimental | Research, a prototype, or a narrow demonstration with important limits.                                |
| Missing      | No implementation found in the named entry points. This alone does not put the feature in alpha scope. |
| Deferred     | Deliberately outside the stated release scope.                                                         |

## Verification record

Local focused checks on 16 December 2026. Source links in the tables indicate where to inspect coverage. Only the following checks ran in this audit.

| Surface                                                            | Executed evidence                                                                                                                                                                    | Result                                                                               |
| ------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------ |
| [Python engine](engine/tests/)                                     | Checklist, engineering and design tools, redesign, completion, objectives, brief, manufacturing, geometry bridge and GLB, Bench, calibration, physics and automatic structural cases | 81 passed                                                                            |
| [CAD pipeline](engine/tests/test_pipeline.py)                      | Regeneration, contract drift, automatic placement, nested placement, arm redesign, plus [inertia](engine/tests/test_inertia.py) and [bearing](engine/tests/test_bearing.py) suites   | 19 passed                                                                            |
| [Viewer](../packages/workbench-viewer/src/)                        | Package tests covering the solver, joints, controller and experiments                                                                                                                | 86 passed                                                                            |
| [Web workbench](../apps/web/src/components/workbench/)             | Folder logic and Chromium results component                                                                                                                                          | 7 passed                                                                             |
| [Onboarding](../apps/web/src/components/onboarding/)               | Agent setup and project import browser tests                                                                                                                                         | 22 passed                                                                            |
| [Server](../apps/server/src/workspace/WorkspaceFileSystem.test.ts) | Workspace filesystem including history, and [planning checklist](../apps/server/src/design/DesignChecklist.test.ts)                                                                  | 28 passed, 3 symlink cases skipped                                                   |
| [Checkout smoke](scripts/smoke.py)                                 | Built the bracket and stock arm in temporary folders. Required model hashes, solver identity and executed steps for lift and hold at 240 and 480 Hz.                                 | Passed. The bracket was incomplete and the deliberately weak arm failed as expected. |

The 16 December checks excluded hosted CI, paid provider evaluation, independent installation, the full desktop app, native mobile and hardware validation.

## First design and revision rehearsal

On 16 December 2026 a fresh Codex subagent used the installed Windows CLI
in an empty project with ordinary app guidance. No developer repaired its
design. It produced STEP and STL for a six-tool PLA holder, then enlarged
the selected rear-middle bore from 12.6 to 14.6 mm. The selection marker
was supplied from the generated face record. Independent STEP inspection
confirmed the other five bores, 20 mm pitch, 18 mm depth, 3 mm floor and
58 × 38 × 21 mm envelope. Both STL meshes had paired edges. This exercises
the agent and CLI portion of [gate 3](ROADMAP.md#public-alpha-readiness).
That CLI rehearsal did not exercise app selection, installation, undo, redo or physical fit.

**Original coverage gap.** A disposable copy with one front bore enlarged from
8.6 to 10.6 mm still passed. The agent recorded bore sizes in the purpose,
while the executable limits covered only mass and envelope. Existing
[mount checks](engine/src/tcad/pipeline.py#L652) verify declared patterns.
This design had no such contract. Its untagged bore ID also changed after
the edit. [Stable ID tracking](engine/src/tcad/model.py#L135) covers tagged faces.

**Repeat rehearsal.** The [organizer](examples/tool_organizer/design.yaml)
declares six blind bores and seven spacings. Changing one diameter, shifting a
center, shortening a bore, cutting through or thinning the floor each failed
the build. Enlarging the rear middle bore with an approved target change
preserved `holder/face:rear_middle`. A fresh agent also declared all thirteen
checks from the request. The [purpose scan](engine/src/tcad/coverage.py)
flags selected dimensions without a matching declaration. It cannot establish
that every part of a request was captured.
