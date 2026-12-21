![Alberti workshop in the style of a Renaissance machine drawing](./workbench/assets/alberti-workshop.svg)

**Alberti is an open-source CAD workshop for you and your AI agent.** Describe what you want
to make. Your agent can model the parts, assemble them, run checks, revise the design and
prepare STEP and STL files. You can inspect the result in 3D and point to anything you want changed.

**Source alpha 0.1.0-alpha.1** · [Get started](#try-it-from-source) · [Bring an agent](#use-your-own-agent) · [Repair a robot](#can-your-agent-fix-pip) · [Browse designs](./workbench/examples/)

[Watch the launch film](#launch-film) · [Download the source alpha](https://github.com/jacobweinberg-web/Alberti-Alpha/releases/tag/alberti-v0.1.0-alpha.1) · [Report a bug](https://github.com/jacobweinberg-web/Alberti-Alpha/issues/new/choose)

Alberti is an unofficial fork of [T3 Code](https://github.com/pingdotgg/t3code). T3 Tools, Inc. has no affiliation with Alberti and does not endorse or maintain it.

## Launch film

Watch an agent fix a robot head that slips off its base, then see how a single ring opens a twelve-leaf iris.

https://github.com/user-attachments/assets/76eef8b7-b98d-4487-9078-533cfce05704

[Download the film](https://github.com/jacobweinberg-web/Alberti-Alpha/releases/download/alberti-v0.1.0-alpha.1/Alberti-Launch.mp4) · 1 min 58 sec · 1080p MP4 · English captions

## How it works

> Make a keepsake box with a hinged lid and a drawer. Keep it under 50 mm tall when
> closed. Give the drawer 30 mm of travel. Check both motions, fix any collisions and
> show me what you couldn't verify.

1. **Give the agent a brief.** Bring your own agent, such as Codex or Claude Code.
   It writes editable [build123d](https://github.com/gumyr/build123d) parts and records the design requirements.
2. **Review the build.** Alberti shows the assembly and the checks that passed, failed or
   remain open. The agent can use those results to revise the geometry and try again.
3. **Point to a change.** Select a part or face and ask for a revision. Compare results,
   undo an edit or bring it back without asking the agent again.
4. **Export the revision.** Get the assembly, individual parts, parts list, assembly notes
   and check report. Failed checks block export. Incomplete checks allow a review package only.

## Can your agent fix Pip?

Pip's head turns 60° each way. In the broken version it also pulls straight out.
The simulated hinge hides the problem. The robot has a second fault that the
simulation hides too. Can your agent find both and fix them without changing the brief?

|                                            Broken assembly                                             |                                            Agent repair                                            |                               Repaired robot under torque                                |
| :----------------------------------------------------------------------------------------------------: | :------------------------------------------------------------------------------------------------: | :--------------------------------------------------------------------------------------: |
| ![Neck section with hooks narrower than the bore and an empty slot](./workbench/assets/pip-before.png) | ![The hooks catch below the ledge and a key sits in the slot](./workbench/assets/pip-repaired.png) | ![Orange robot head turned on a freestanding gray base](./workbench/assets/pip-turn.png) |

In one blind trial, a Codex agent using the [Alberti skill](./skills/alberti-cad/SKILL.md)
fixed both defects on its first verification attempt. All 19 benchmark checks passed.
The general build verdict stayed **incomplete**. The standard report lacks two diameter
measurements and flags the supports needed to print the head.

[Run the repair challenge](./workbench/engine/benchmarks/README.md#robot-repair-challenge)
or open the [working example](./workbench/examples/turning_robot/README.md) in **Simulate**.
The challenge uses assumed friction and hand torques. **Simulation is experimental.**
A pass covers only the checks that ran. Verify physical fit, strength and safety independently.

## Try it from source

This alpha runs locally from a checkout. Start with [Git](https://git-scm.com/),
[Vite+](https://vite.plus), [uv](https://docs.astral.sh/uv/) and an agent you can sign in to.
The included example and the CLI work without a model subscription.

> **Only build or export designs you trust.** Both actions execute the design's Python
> code on your machine. Review [what stays local and what your provider can see](./workbench/PRIVACY.md).

If you downloaded a source archive, extract it to a short path first. To clone the
repository instead, run the following commands.

```sh
git -c core.longpaths=true clone --depth 1 https://github.com/jacobweinberg-web/Alberti-Alpha.git
cd Alberti-Alpha
```

From the checkout root, set up the locked engine and the web app.

```sh
uv sync --project workbench/engine --python 3.12 --frozen --extra agent --extra mesh
vp i --frozen-lockfile
```

Put the engine on the path of the terminal that starts Alberti. Repeat this step when
opening a new terminal.

```powershell
# Windows PowerShell
$env:Path = "$PWD/workbench/engine/.venv/Scripts;$env:Path"
```

```sh
# macOS or Linux
export PATH="$PWD/workbench/engine/.venv/bin:$PATH"
```

```sh
tcad build workbench/examples/hinged_box
vp run dev --home-dir ~/.alberti --no-seed --no-auto-bootstrap-project-from-cwd
```

Open the private pairing link printed in the terminal. The launch command keeps server
data in `~/.alberti`. Each time you open the workshop, the news board shows the latest updates.

- Paste the [keepsake box brief](#how-it-works) and choose **New design**. Alberti opens
  a separate project. Review the brief, model and permissions, then press **Send**.
  The newspaper icon in the sidebar reopens **Workshop news**.
- **Open project** opens the **Add project** picker. Choose **Local folder** and select
  `workbench/examples/hinged_box` to inspect the example you just built. You can also get
  there from **Projects** (the folder beside Search) → **Add project**.

For a first edit, select the drawer in **3D model** and send the agent this request.

> Widen the drawer pull from 16 to 24 mm. Keep the 30 mm travel and the existing limits.
> Rebuild, check for interference and prepare a review export if the checks allow it.

<details>
<summary>Check your installation without editing the examples</summary>

```sh
uv run --project workbench/engine --frozen --extra agent --extra mesh python workbench/scripts/smoke.py
```

The bracket's load check stays unresolved. The arm should fail both lift and hold
at two simulation rates. Both outcomes are intentional.

See [engine setup](./workbench/README.md#installing-the-engine) if your agent cannot find
`tcad`.

</details>

## Use your own agent

- **CLI** — Run `tcad guide` in a terminal that has the engine on its path. Use
  `tcad init my-part`, `tcad build my-part --json` and `tcad visual my-part` to
  inspect a starter design. A zero exit code can include incomplete checks.
- **Skill** — Copy the entire [alberti-cad](./skills/alberti-cad) folder into a
  skill directory supported by your agent, such as `~/.agents/skills/` for Codex.
  Start your agent from that terminal and ask it to use `$alberti-cad` on a trusted design.
- **MCP** — [Connect a local stdio client](./workbench/README.md#stdio-mcp) to inspect
  a bound project's latest checks, stale evidence, retention and visual packet. Use a
  shell-enabled agent to edit and rebuild. MCP inspection alone cannot change the design.

To compare different models, give each one a fresh copy of the
[challenge](./workbench/engine/benchmarks/README.md#robot-repair-challenge) with the
same brief, solver and attempt budget. No particular model ID is required.

## Where it is going

The [workbench manual](./workbench/README.md) explains how to
[try design variants automatically](./workbench/README.md#automatic-design-completion).
The [feature registry](./workbench/FEATURES.md) records current limits and the
[public alpha checklist](./workbench/ROADMAP.md#public-alpha-readiness) tracks release readiness.

## Credits and license

The [MIT License](./LICENSE) covers the source code. T3 Tools retains its
[trademarks and branding](./TRADEMARK.md).
