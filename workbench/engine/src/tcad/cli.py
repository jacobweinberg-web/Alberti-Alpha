"""Command line entry point: `tcad init`, `add`, `parts`, `build`, `plan`, `guide`, `checklist`, `view`, `context` and `validate`."""

from __future__ import annotations

import argparse
import contextlib
import json
import re
import shutil
import sys
import textwrap
from pathlib import Path
from typing import TYPE_CHECKING

from tcad import checklist

GUIDES = ("planning", "concepts", "requirements", "geometry", "assembly", "motion", "review")

# `tcad.schema` and `tcad.pipeline` load the geometry kernel, which takes seconds, so only the
# commands that need them import them.
if TYPE_CHECKING:
    from tcad.pipeline import Report
    from tcad.schema import DesignTree, SubsystemNode

_MARK = {"pass": "ok  ", "fail": "FAIL", "not_checked": "--  "}


_VERDICT = {
    "failed": "CHECKS FAILED",
    "incomplete": "verification incomplete",
    "passed": "all checks passed",
}


def _print_report(report: Report) -> None:
    print(f"{report.design}: {_VERDICT[report.to_json()['verdict']]}")
    for line in report.summary:
        print(f"  Works: {line}")
    for line in report.open:
        print(f"  Still open: {line}")
    for line in report.not_checked:
        print(f"  Not checked: {line}")
    for check in report.checks:
        print(f"  {_MARK[check.status]} {check.kind:<17} {check.subject:<34} {check.detail}")
    for row in report.budgets:
        print(f"  {_MARK[row['status']]} {'budget':<17} {row['subject'] + ' ' + row['metric']:<34} {row['detail']}")
    for row in report.requirements:
        print(f"  {_MARK[row['status']]} {'requirement':<17} {row['id']:<34} {row['statement']} ({row['detail']})")
    if report.hardware:
        parts = [f"{row['count']} x {row['size']} {row['kind']}" for row in report.hardware]
        print(f"  Hardware: {', '.join(parts)}")
    snapped = [f"{piece} ({row['from'][len('connection:'):]})" for piece, row in report.placements.items() if row["from"].startswith("connection:")]
    if snapped:
        print(f"  placed by connections: {', '.join(snapped)}")
    if report.changed:
        print(f"  changed since last run: {', '.join(report.changed)}")
    if report.stale:
        print(f"  affected by those changes: {', '.join(report.stale)}")
    if report.ids_removed:
        print(f"  stable IDs that disappeared: {', '.join(report.ids_removed)}")
    if report.ids_added:
        print(f"  new stable IDs: {', '.join(report.ids_added)}")


def selection_context(tree: DesignTree, entity_id: str) -> dict:
    """What an agent needs to act on a clicked entity: the entity, its source line, and
    the contract of the subsystem that encloses it. A whole subsystem can be clicked too:
    its ID gives the same contract without a face."""
    from tcad.pipeline import BUILD_DIR, stale
    from tcad.schema import SchemaError

    path = tree.root / BUILD_DIR / "entities.json"
    if not path.is_file():
        raise SchemaError(f"{path}: not found, run `tcad build` first")
    entities = json.loads(path.read_text(encoding="utf-8"))["entities"]
    entity = next((candidate for candidate in entities if candidate["id"] == entity_id), None)
    node = tree.by_id().get(entity_id if entity is None else entity["subsystem"])
    if node is None:
        raise SchemaError(f"no entity or subsystem '{entity_id}' in the last build")

    spec = node.spec
    names = set() if entity is None else {entity["tag"], *entity["aliases"]} - {None}
    report_path = tree.root / BUILD_DIR / "report.json"
    last = json.loads(report_path.read_text(encoding="utf-8")) if report_path.is_file() else {}
    if not last or stale(tree, last):
        raise SchemaError("Selection is missing current build evidence. Run `tcad build` before requesting context.")
    checks = {check["id"]: {"status": check["status"], "detail": check["detail"]} for check in last.get("checks", [])}
    from tcad import objectives
    from tcad.shaft_catalog import recommendations
    context: dict = {
        **recommendations(spec),
        "objectives": objectives.inspect(tree),
        "calibration": last.get("calibration", {}),
        "input_bounds": {r["id"]: r["input_bounds"] for r in last.get("requirements", [])
                         if r.get("input_bounds")},
        "input_sensitivity": {r["id"]: r["input_sensitivity"] for r in last.get("requirements", [])
                              if r.get("input_sensitivity")},
        "open": last.get("open", []),
        "entity": entity,
        "subsystem": {
            "id": spec.id,
            "name": spec.name,
            "directory": node.directory.relative_to(tree.root).as_posix(),
            # Its pose in its parent as last built, and whether a connection or `placement` set it.
            "placement": last.get("placements", {}).get(spec.id),
            # The hinges and slides that move it, at the pose above, each with what holding it takes.
            "joints": [
                {**joint, "drive_check": checks.get(f"drive:{joint['id']}"), "attachment_check": checks.get(f"attachment:{joint['id']}")}
                for joint in last.get("joints", [])
                if spec.id in (joint["piece"], joint.get("driven_by")) or spec.id in joint["moves"]
            ],
            "material": spec.material.model_dump() if spec.material else None,
            "budgets": spec.budgets.model_dump(exclude_none=True),
            "interfaces": [interface.model_dump() for interface in spec.interfaces],
        },
        # Interfaces this face is part of: changing it changes a contract with a neighbour.
        "in_interfaces": [
            interface.id
            for interface in spec.interfaces
            if interface.face in names or interface.bolt_pattern.holes in names
        ],
        # A fastened connection carries what its screws came to in the last build.
        "connections": [
            {
                **connection.model_dump(exclude_unset=True),
                **({"fasten_check": checks.get(f"fasten:{connection.id}")} if connection.fasten else {}),
            }
            for connection in tree.spec.connections
            if spec.id in connection.pieces
        ],
    }
    if spec.bought:
        context["shaft_fits"] = [row for row in last.get("checks", []) if row["kind"] == "shaft_fit"
                                 and ("nominal_mates" in context or row["subject"].startswith(spec.id + "."))]
        context["shaft_assembly"] = [row for row in last.get("checks", [])
                                     if row["kind"].startswith("shaft_") and row["kind"] != "shaft_fit"]
    if entity is None:
        del context["entity"], context["in_interfaces"]
        context["source"] = {"file": (node.directory / spec.source).relative_to(tree.root).as_posix()} if spec.source else None
        return context
    source = entity.get("source")
    if source:
        lines = (tree.root / source["file"]).read_text(encoding="utf-8").splitlines()
        first = max(source["line"] - 3, 1)
        context["source"] = {
            **source,
            "excerpt": [
                {"line": number, "text": lines[number - 1]}
                for number in range(first, min(source["line"] + 2, len(lines)) + 1)
            ],
        }
    return context


_STARTER_DESIGN = """\
schema: tcad/design@0
id: {id}
name: {name}

requirements: []

budgets: {{}}

subsystems:
  - body
"""

_STARTER_SUBSYSTEM = """\
schema: tcad/subsystem@0
id: body
name: Body
source: model.py
material:
  name: PLA
  density_g_cm3: 1.24
"""

_STARTER_MODEL = """\
from build123d import Align, Axis, Box, BuildPart

from tcad import Model

LENGTH, WIDTH, HEIGHT = 40, 30, 10


def build() -> Model:
    model = Model()
    with BuildPart() as body:
        Box(LENGTH, WIDTH, HEIGHT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        model.tag("top", body.faces().sort_by(Axis.Z)[-1])
    model.part = body.part
    return model
"""

def _made(material) -> str:
    from tcad.pipeline import _PRINTABLE

    made = material.made or ("print" if _PRINTABLE.search(material.name) else None)
    return {"print": "printed", "buy": "bought", "workshop": "made in a workshop"}.get(made, "made how? not said")  # type: ignore[arg-type]


def _join(connection, needs: dict[str, float | None]) -> str:
    from tcad.schema import piece_of

    moving = piece_of(connection.put or connection.b)
    still = piece_of(connection.onto or connection.a)
    if connection.fasten:
        kind = "hex bolts" if connection.fasten.head == "hex" else "screws"
        how = f"screwed to {still} with {connection.fasten.screw} {kind}" + (" and nuts" if connection.fasten.nut else "")
    elif connection.a:
        how = f"bolted to {still}, no screws named"
    else:
        how = f"sits on {still}"
    joint = connection.hinge or connection.slide
    if joint is None:
        return f"{moving}: {how}, fixed"
    if connection.hinge:
        low, high = connection.hinge.range_deg
        motion = "spins" if high - low >= 360 else f"turns {low:g} to {high:g} degrees"
    else:
        low, high = connection.slide.range_mm  # type: ignore[union-attr]
        motion = f"slides {low:g} to {high:g} mm"
    if joint.drive:
        driver = f"driven by {joint.drive.name or 'a motor with no name'}"
    elif joint.hold:
        driver = "by hand, swings freely" if joint.hold.strip().lower() == "free" else f"by hand, held by {joint.hold}"
    elif needs.get(connection.id) == 0:
        driver = "by hand, and gravity does not move it"
    else:
        driver = "by hand, nothing holds it yet"
    return f"{moving}: {how}, {motion}, {driver}"


def _drive_story(connection, tree: DesignTree) -> str | None:
    """The chain from a joint's drive to what it moves, and what it must do while working: the
    choice that decides most about a powered design, in a few lines."""
    from tcad.schema import piece_of

    spec = connection.hinge or connection.slide
    if spec is None or spec.drive is None:
        return None
    drive, working = spec.drive, spec.working
    moving = piece_of(connection.put or connection.b)
    kind = "hinge" if connection.hinge else "slide"
    unit = "N mm" if kind == "hinge" else "N"
    bought = tree.by_id()[drive.part].spec.bought if drive.part else None
    about = piece_of(connection.hinge.about) if connection.hinge and connection.hinge.about else None
    name = drive.name or "the drive"
    gearbox = f" through its built-in {bought.gearbox_ratio:.0f}:1 gearbox" if bought and bought.gearbox_ratio else ""
    route = "directly" if drive.part and about in (None, drive.part) else f"through {about}" if about else "by a path not modelled"
    lines = [f"  {moving}: {name} turns it{gearbox}, {route}." if kind == "hinge" else f"  {moving}: {name} moves it{gearbox}, {route}."]
    gives = []
    if drive.gives is not None:
        gives.append(f"{drive.gives:g} {unit} {'at stall' if bought else '(as written)'}")
    if bought and bought.rated_torque_n_mm and kind == "hinge":
        gives.append(f"{bought.rated_torque_n_mm:g} {unit} running")
    if drive.speed is not None:
        gives.append(f"{drive.speed / 6:g} rpm with no load" if kind == "hinge" else f"{drive.speed:g} mm/s")
    if gives:
        lines.append(f"    It gives {', '.join(gives)}.")
    if working is None:
        lines.append("    What it works against is not written: the motor is chosen only for holding still against gravity.")
        return "\n".join(lines)
    pace = f" at {working.speed / 6:g} rpm" if working.speed is not None and kind == "hinge" else f" at {working.speed:g} mm/s" if working.speed is not None else ""
    need = f"about {working.needs:g} {unit}" if working.needs is not None else "an amount not known yet"
    lines.append(f"    It must work against {working.against}{pace}: {need}, {'measured' if working.measured else 'estimated'} ({working.basis}).")
    if working.needs is None or not working.measured or not (bought and bought.rated_torque_n_mm):
        lines.append("    The motor choice is provisional until that torque is known and the motor's running torque covers it; its stall torque is not a running torque.")
    return "\n".join(lines)


def design_plan(tree: DesignTree, listed: list[dict] | None = None) -> str:
    """The design in plain words, from its files: what it is for, each piece and how it is made,
    how the pieces join and what moves them, and how the last build went."""
    from tcad.pipeline import BUILD_DIR, designer, stale, verification_status

    spec = tree.spec
    listed = checklist.items() if listed is None else listed
    lines = [f"{spec.name}: {spec.purpose or 'purpose not written yet'}"]
    from tcad import objectives
    memory = objectives.inspect(tree)
    if memory["changes"]:
        lines.append("Pending objective differences: " + ", ".join(memory["changes"]))
        if "purpose" in memory["changes"]:
            lines.append("Saved purpose: " + str(memory["changes"]["purpose"]["saved"]))
    if spec.question:
        lines += [f"Still to ask the person: {spec.question}"]
    lines += [f"Held down by {spec.mounted}." if spec.mounted else "Stands free on its own base."]
    built_in = [item["id"] for item in listed if item["section"] == "plan" and item["on"] and not item["own"]]
    own = [item["id"] for item in listed if item["section"] == "plan" and item["on"] and item["own"]]
    lines += [f"Planning questions: {', '.join(built_in) or 'none built in'}" + (f"; the person's own: {', '.join(own)}" if own else "") + "."]
    lines += ["", "Pieces:"]
    report_path = tree.root / BUILD_DIR / "report.json"
    last = json.loads(report_path.read_text(encoding="utf-8")) if report_path.is_file() else None
    outdated = last is not None and stale(tree, last)
    if outdated:
        last = None
    making = (last or {}).get("pieces", {})
    for node in tree.walk():
        piece = node.spec
        made = "" if piece.material is None else f", {piece.material.name}, {_made(piece.material)}"
        how = making.get(piece.id, {}).get("how")
        risk = "" if piece.risk is None else f", harm if it breaks {piece.risk.rating}/10"
        does = f": {piece.purpose}" if piece.purpose else ""
        lines.append(f"  {piece.id} ({piece.name}{made}{f', {how}' if how and making[piece.id].get('made') == 'print' else ''}{risk}){does}")
    needs = {joint["id"]: joint["needs"] for joint in (last or {}).get("joints", [])}
    tiers: dict[str | None, list[str]] = {}
    for node in tree.walk():
        piece = node.spec
        if piece.source is None or piece.bought is not None or (piece.material is not None and piece.material.made == "buy"):
            continue
        rated = piece.difficulty.rating if piece.difficulty else None
        tiers.setdefault(designer(piece.risk.rating if piece.risk else None, rated, bool(node.children)), []).append(piece.id)
    names = {"small": "a small, fast model", "standard": "a standard model", "strongest": "the strongest model",
             "split": "split into smaller pieces first", None: "difficulty not rated yet"}
    lines += ["", "Who designs each piece:"]
    lines += [f"  {names[who]}: {', '.join(tiers[who])}" for who in names if who in tiers]
    if spec.connections:
        lines += ["", "How they join:"]
        lines += [f"  {_join(connection, needs)}" for connection in spec.connections]
    driving = [line for connection in spec.connections if (line := _drive_story(connection, tree))]
    if driving:
        lines += ["", "What drives it, and what it must do:"]
        lines += driving
    if outdated:
        lines += ["", "The design files or objectives changed since the last build. Its verdict no longer applies. Build it again."]
    elif last is not None:
        if last.get("hardware"):
            lines += ["", "Hardware: " + ", ".join(f"{row['count']} x {row['size']} {row['kind']}" for row in last["hardware"])]
        rows = last.get("checks", []) + last.get("budgets", []) + last.get("requirements", [])
        failed = sum(row["status"] == "fail" for row in rows)
        open_ = sum(row["status"] == "not_checked" for row in rows)
        said = _VERDICT[verification_status(last)] if failed == 0 else f"{failed} {'check' if failed == 1 else 'checks'} failed"
        lines += ["", f"Last build: {said}, {open_} not checked."]
        lines += [f"  Works: {line}" for line in last.get("summary", [])]
        lines += [f"  Still open: {line}" for line in last.get("open", [])]
        lines += [f"  Not checked: {line}" for line in last.get("not_checked", [])]
    else:
        lines += ["", "Not built yet."]
    return "\n".join(lines)


def _print_checklist(listed: list[dict]) -> None:
    print(f"Checklist ({checklist.user_file()}). {checklist.RULE}")
    width = max(len(item["id"]) for item in listed)
    for section, heading in (("plan", "Planning"), ("review", "Review")):
        print(f"\n{heading}:")
        for item in listed:
            if item["section"] == section:
                mark = "[x]" if item["on"] else "[ ]"
                print(f"  {mark} {item['id']:<{width}}  {'yours   ' if item['own'] else 'built in'}  {item['title']}")
    print('\nChange it: tcad checklist add "<question>" [--review], off <id>, on <id>, remove <id>, reset.')


def _checklist(arguments: argparse.Namespace) -> int:
    action, value = arguments.action, arguments.value
    if action is None and value is not None:
        raise checklist.ChecklistError(f"unexpected '{value}'; did you mean `tcad checklist add \"{value}\"`?")
    if action in ("add", "off", "on", "remove") and value is None:
        raise checklist.ChecklistError(f"`tcad checklist {action}` needs {'the question' if action == 'add' else 'an id'}")
    if action not in (None, "add") and arguments.review:
        raise checklist.ChecklistError("--review goes with `add` only")
    if arguments.agent:
        if action is not None or arguments.json:
            raise checklist.ChecklistError("--agent only prints the questions in force")
        print(checklist.for_agent())
        return 0
    said = None
    if action == "add":
        identifier = checklist.add(value, "review" if arguments.review else "plan")
        said = f"added '{identifier}' to the {'review' if arguments.review else 'planning'} questions"
    elif action in ("off", "on"):
        checklist.switch(value, action == "on")
        said = f"'{value}' is {action}"
    elif action == "remove":
        checklist.remove(value)
        said = f"removed '{value}'"
    elif action == "reset":
        aside = checklist.reset()
        said = f"back to the built-in questions; the previous checklist is kept as {aside}" if aside else "already the built-in questions"
    listed = checklist.items()
    if arguments.json:
        print(json.dumps({"file": str(checklist.user_file()), **({"added": identifier} if action == "add" else {}), "items": listed}, indent=2))
    elif said:
        print(said)
    else:
        _print_checklist(listed)
    return 0


def init_design(root: Path, name: str | None) -> None:
    from tcad.schema import SchemaError

    if root.exists() and any(root.iterdir()):
        raise SchemaError(f"{root}: directory is not empty")
    identifier = "".join(char if char.isalnum() else "_" for char in root.resolve().name.lower()).strip("_")
    if not identifier or not identifier[0].isalpha():
        identifier = f"design_{identifier}".rstrip("_")
    (root / "body").mkdir(parents=True)
    files = {
        "design.yaml": _STARTER_DESIGN.format(id=identifier, name=name or root.resolve().name),
        "body/subsystem.yaml": _STARTER_SUBSYSTEM,
        "body/model.py": _STARTER_MODEL,
        "AGENTS.md": (Path(__file__).parent / "templates" / "AGENTS.md").read_text(encoding="utf-8"),
        # Claude Code reads CLAUDE.md; this keeps one set of instructions for every agent.
        "CLAUDE.md": "@AGENTS.md\n",
        ".gitignore": "build/\n__pycache__/\n",
    }
    for relative, content in files.items():
        (root / relative).write_text(content, encoding="utf-8")


def _dump(data: dict, like: str) -> str:
    """`data` in the format of the file text `like`: JSON stays JSON, anything else is YAML."""
    import yaml

    if like.lstrip().startswith("{"):
        return json.dumps(data, indent=2) + "\n"
    return yaml.safe_dump(data, sort_keys=False, default_flow_style=None, allow_unicode=True)


def _append_to_lists(path: Path, additions: dict[str, list]) -> None:
    """Add entries to top-level lists in a YAML or JSON file. Block-style YAML is edited in place
    so its comments survive; anything else, or an edit that would not read back right, is rewritten."""
    import yaml

    text = path.read_text(encoding="utf-8")
    data = yaml.safe_load(text)
    for key, entries in additions.items():
        data[key] = [*(data.get(key) or []), *entries]
    edited: str | None = None if text.lstrip().startswith("{") else text.rstrip("\n") + "\n"
    for key, entries in additions.items():
        if edited is None or not entries:
            continue
        lines = edited.splitlines(keepends=True)
        start = next((index for index, line in enumerate(lines) if line.startswith(f"{key}:")), None)
        block = yaml.safe_dump(entries, sort_keys=False, default_flow_style=False, allow_unicode=True)
        if start is None:
            edited = edited.rstrip("\n") + f"\n\n{key}:\n" + textwrap.indent(block, "  ")
            continue
        if lines[start].split("#")[0].strip() != f"{key}:":
            edited = None
            continue
        end = start + 1
        while end < len(lines) and (lines[end][:1] in (" ", "-", "#") or not lines[end].strip()):
            end += 1
        while end > start + 1 and not lines[end - 1].strip():
            end -= 1
        items = [line for line in lines[start + 1 : end] if line.lstrip().startswith("- ")]
        margin = re.match(r"\s*", items[0]).group() if items else "  "  # type: ignore[union-attr]
        lines.insert(end, textwrap.indent(block, margin))
        edited = "".join(lines)
    try:
        kept = edited is not None and yaml.safe_load(edited) == data
    except yaml.YAMLError:
        kept = False
    path.write_text(edited if kept else _dump(data, text), encoding="utf-8")  # type: ignore[arg-type]


PARTS_DIR = Path(__file__).parent / "parts"


def catalog() -> dict[str, SubsystemNode]:
    """The parts library: each bought part by its catalog ID, such as `servo/sg90`."""
    from tcad.schema import SUBSYSTEM_FILE, SchemaError, load_subsystem

    parts: dict[str, SubsystemNode] = {}
    for path in sorted(PARTS_DIR.glob(f"*/*/{SUBSYSTEM_FILE}")):
        node = load_subsystem(path.parent)
        expected = f"{path.parent.parent.name}/{path.parent.name}"
        if node.spec.bought is None or node.spec.bought.catalog != expected:
            raise SchemaError(f"{path}: a library part says `bought: {{ catalog: {expected} }}`")
        parts[expected] = node
    return parts


def describe_part(node: SubsystemNode) -> str:
    """One line on a library part: what it is and the numbers a design uses."""
    from tcad.pipeline import N_MM_PER_KG_CM

    bought = node.spec.bought
    assert bought is not None
    numbers: list[str] = []
    if bought.torque_n_mm:
        numbers.append(f"{bought.torque_n_mm:g} N mm ({bought.torque_n_mm / N_MM_PER_KG_CM:.3g} kg cm)")
    if bought.force_n:
        numbers.append(f"{bought.force_n:g} N")
    if bought.speed_deg_s:
        numbers.append(f"{bought.speed_deg_s:g} degrees/s")
    if bought.speed_rpm:
        numbers.append(f"{bought.speed_rpm:g} rpm")
    if bought.speed_mm_s:
        numbers.append(f"{bought.speed_mm_s:g} mm/s")
    if bought.voltage_v:
        numbers.append(f"{bought.voltage_v:g} V")
    if bought.current_a:
        numbers.append(f"up to {bought.current_a:g} A")
    said = f" ({', '.join(numbers)})" if numbers else ""
    return f"{bought.catalog}: {node.spec.name}{said}. {node.spec.purpose or ''}".rstrip()


def add_piece(root: Path, source: Path) -> str:
    """Copy a piece folder, or every piece of another design as one new piece, into the design at
    `root` and list it in its design.yaml. IDs that are taken get a number. Returns the new ID."""
    import yaml

    from tcad.pipeline import BUILD_DIR
    from tcad.schema import DESIGN_FILE, SUBSYSTEM_FILE, SchemaError, load_design, load_subsystem, piece_of

    tree = load_design(root)
    source = source.resolve()
    taken = set(tree.by_id())
    renames: dict[str, str] = {}

    def fresh(identifier: str, used: set[str]) -> str:
        candidate, number = identifier, 2
        while candidate in used:
            candidate, number = f"{identifier}_{number}", number + 1
        used.add(candidate)
        return candidate

    def copy(node: SubsystemNode, into: Path) -> None:
        """Copy a piece and the pieces inside it into folder `into`, renaming any whose ID is taken."""
        for inner in node.walk():
            renames[inner.spec.id] = fresh(inner.spec.id, taken)
        target = into / renames[node.spec.id]
        shutil.copytree(node.directory, target, ignore=shutil.ignore_patterns(BUILD_DIR, "__pycache__"))

        def rename(inner: SubsystemNode, folder: Path) -> None:
            for child in inner.children:
                if renames[child.spec.id] != child.spec.id:
                    (folder / child.spec.id).rename(folder / renames[child.spec.id])
                rename(child, folder / renames[child.spec.id])
            new_children = [renames[child.spec.id] for child in inner.children]
            if renames[inner.spec.id] != inner.spec.id or new_children != inner.spec.children:
                path = folder / SUBSYSTEM_FILE
                text = path.read_text(encoding="utf-8")
                data = yaml.safe_load(text)
                data["id"] = renames[inner.spec.id]
                if new_children:
                    data["children"] = new_children
                path.write_text(_dump(data, text), encoding="utf-8")

        rename(node, target)

    connections: list[dict] = []
    if (source / DESIGN_FILE).is_file():
        other = load_design(source)
        identifier = fresh(other.spec.id, taken)
        (tree.root / identifier).mkdir()
        for node in other.subsystems:
            copy(node, tree.root / identifier)
        assembly: dict = {"schema": "tcad/subsystem@0", "id": identifier, "name": other.spec.name}
        budgets = other.spec.budgets.model_dump(exclude_none=True)
        if budgets:
            assembly["budgets"] = budgets
        assembly["children"] = [renames[node.spec.id] for node in other.subsystems]
        (tree.root / identifier / SUBSYSTEM_FILE).write_text(_dump(assembly, ""), encoding="utf-8")
        connection_ids = {connection.id for connection in tree.spec.connections}
        for connection in other.spec.connections:
            entry = connection.model_dump(mode="json", exclude_unset=True)
            entry["id"] = fresh(connection.id, connection_ids)
            ends = [(entry, key) for key in ("a", "b", "put", "onto")] + [(entry.get("hinge", {}), "about")]
            for holder, key in ends:
                if key in holder:
                    piece = piece_of(holder[key])
                    holder[key] = renames[piece] + holder[key][len(piece) :]
            connections.append(entry)
    elif (source / SUBSYSTEM_FILE).is_file():
        node = load_subsystem(source)
        copy(node, tree.root)
        identifier = renames[node.spec.id]
    else:
        raise SchemaError(f"{source}: neither a piece (no {SUBSYSTEM_FILE}) nor a design (no {DESIGN_FILE})")

    _append_to_lists(tree.root / DESIGN_FILE, {"subsystems": [identifier], "connections": connections})
    return identifier


def _build(arguments: argparse.Namespace) -> int:
    from tcad.rebuild_child import Rebuild

    # The child that runs the design code loads the kernel while this process does; it runs
    # nothing until `run` has loaded and read all it judges by and tells it to go.
    with Rebuild(arguments.design) if arguments.design.is_dir() else contextlib.nullcontext() as early:
        from tcad.history import record
        from tcad.pipeline import run
        from tcad.schema import SchemaError

        try:
            report, tree = run(arguments.design, expect_requirements=arguments.expect_requirements,
                               expect_physics=arguments.expect_physics, rebuild=early)
        except SchemaError as error:
            print(f"error: {error}", file=sys.stderr)
            return 2
    verdict = report.to_json()["verdict"]
    version = record(tree, report.ok, verdict)
    visual = {"status": "skipped"}
    if not arguments.no_visual or arguments.require_visual:
        from tcad.visual_review import review_build
        try:
            visual = review_build(tree, report.to_json(), invoke=True)
        except Exception as error:
            visual = {"status": "unavailable", "error": str(error)[:500]}
    from tcad.retention_repair import diagnose_retention
    data = report.to_json()
    retention = diagnose_retention(tree, data)
    if arguments.json:
        print(json.dumps({**data, "visual_review": visual, "retention": retention}, indent=2))
    else:
        _print_report(report)
        print(f"  saved as version {version}")
        for pull in retention:
            if pull["status"] == "fail":
                print(f"  {pull['joint']} retention. {pull['guidance']}")
        print("  visual review:", visual["status"], visual.get("error", ""), visual.get("folder", ""))
        if visual.get("next_action"):
            print(" ", visual["next_action"])
        if travel := visual.get("travel"):
            position = travel["position_mm"]
            reading = "no reading" if position is None else f"{position:g} mm"
            print(f"  preview {travel['joint']} {travel['status']} ({reading}, target {travel['target_mm']:g} mm). "
                  f"{travel['detail']}")
        for finding in visual.get("findings", []):
            print(f"  {finding['view']} - {finding['observation']} {finding['investigate']}")
    if any(check.kind == "engine" for check in report.checks):
        return 3
    if arguments.require_visual and (visual["status"] != "clear" or verdict != "passed"):
        return 1
    if visual["status"] == "issues" or (arguments.require_pass and verdict != "passed"):
        return 1
    return 0 if report.ok else 1


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    if args[:1] == ["tools"]:
        from tcad.engineering_tools import main as tools_main

        return tools_main(args[1:])
    if args[:1] == ["geometry"]:
        from tcad.geometry import main as geometry_main

        return geometry_main(args[1:])
    if args[:1] == ["physics"]:
        from alberti_physics.__main__ import main as lab_main

        return lab_main(args[1:], prog="tcad physics")
    if args[:1] == ["bench"]:
        from alberti_bench.__main__ import main as bench_main

        return bench_main(args[1:], prog="tcad bench")

    parser = argparse.ArgumentParser(prog="tcad")
    commands = parser.add_subparsers(dest="command", required=True)
    structures = commands.add_parser("structures", help="analyze a cantilever or a tetrahedral solid")
    source = structures.add_mutually_exclusive_group(required=True)
    source.add_argument("study", type=Path, nargs="?")
    source.add_argument("--schema", choices=("cantilever", "solid", "step-solid"), help="print the JSON input schema")
    structures.add_argument("--step", type=Path, help="input STEP for a beam or automatic tetrahedral meshing")
    structures.add_argument("--html", type=Path, help="save an interactive stress view to a new HTML file")
    commands.add_parser("tools", help="discover and invoke engineering tools using JSON or MCP")
    commands.add_parser("geometry", help="connect a 3D generation service to the agent through MCP")
    commands.add_parser("physics", help="inspect and compare experimental physics models")
    commands.add_parser("bench", help="score a pendulum solver's submission against frozen reference problems")
    init = commands.add_parser("init", help="create a new design with one starter subsystem")
    init.add_argument("design", type=Path)
    init.add_argument("--name", help="display name, defaults to the directory name")
    add = commands.add_parser("add", help="copy a piece, or a whole design as one piece, into a design")
    add.add_argument("design", type=Path)
    add.add_argument("--json", action="store_true")
    add.add_argument("source", type=Path, help="a piece folder (with subsystem.yaml), a design folder, or a part from `tcad parts`")
    goals = commands.add_parser("objectives", help="review saved and proposed design objectives")
    goals.add_argument("design", type=Path)
    goals.add_argument("--accept", metavar="PROPOSAL_SHA256")
    goals.add_argument("--reason")
    goals.add_argument("--move-connector", metavar="REQUIREMENT", help="pin a single connector move before editing")
    goals.add_argument("--to-mm", type=float, nargs=3, metavar=("X", "Y", "Z"))
    parts = commands.add_parser("parts", help="search the parts library by name or ID")
    parts.add_argument("query", nargs="*", help="for example M4 bolt")
    parts.add_argument("--json", action="store_true")
    complete = commands.add_parser("complete", help="search declared parameter choices and export a passing design")
    complete.add_argument("design", type=Path)
    complete.add_argument("--out", type=Path, required=True, help="new directory outside the design")
    redesign = commands.add_parser("redesign", help="verify designer proposals from JSON lines and export the first pass")
    redesign.add_argument("design", type=Path)
    redesign.add_argument("--piece", required=True)
    redesign.add_argument("--out", type=Path, required=True)
    redesign.add_argument("--attempts", type=int, default=5)
    designer = redesign.add_mutually_exclusive_group()
    designer.add_argument("--proposals", type=Path, help="replay a JSONL file instead of requesting proposals on stdio")
    designer.add_argument("--agent", nargs=argparse.REMAINDER, help="trusted designer command and arguments, supplied last")
    export = commands.add_parser("export", help="rebuild and export STEP, STL, parts list and assembly notes")
    export.add_argument("design", type=Path)
    export.add_argument("--out", type=Path, required=True, help="new directory for the package")
    build = commands.add_parser("build", help="rebuild the geometry and run every check")
    build.add_argument("design", type=Path)
    build.add_argument("--expect-physics", metavar="SHA256", help="require the reference report's physics_sha256")
    build.add_argument("--expect-requirements", metavar="SHA256", help="reject changes to the reference report's requirements_sha256")
    build.add_argument("--json", action="store_true", help="print the report as JSON")
    build.add_argument("--no-visual", action="store_true", help="skip inspection images for intermediate builds")
    visual = commands.add_parser("visual", help="prepare a blind review or record findings for the current model")
    visual.add_argument("design", type=Path)
    visual.add_argument("--submit", type=Path, help="review JSON matching the visual packet")
    repair = commands.add_parser("check-repair", help="compare controlled slide trials before and after one change")
    repair.add_argument("original", type=Path)
    repair.add_argument("candidate", type=Path)
    mode = repair.add_mutually_exclusive_group()
    mode.add_argument("--friction-joint", metavar="JOINT", help="compare a single explicit dry resistance change")
    mode.add_argument("--replacement-drive", action="store_true", help="compare a new stall rating under changed requirements")
    mode.add_argument("--retainer", metavar="PIECE", help="verify a guide or keeper revision against a failed pull check")
    for command in (build, export, redesign):
        command.add_argument("--require-visual", action="store_true", help="require passing engineering checks and a clear current review")
    for command in (build, export):
        command.add_argument("--require-pass", action="store_true",
                             help="reject incomplete checks as well as failures before accepting the build or publishing files")
    structures.add_argument("--require-pass", action="store_true", help="also require the structural screening verdict to pass")
    context = commands.add_parser("context", help="print the context for a selected entity")
    context.add_argument("design", type=Path)
    context.add_argument("entity")
    guide = commands.add_parser("guide", help="show the design workflow and checklist, or one detailed guide")
    guide.add_argument("topic", nargs="?", choices=(*GUIDES, "all"))
    concept = commands.add_parser("concept", help="preview a trusted assembly on a copy without recording a build")
    concept.add_argument("design", type=Path)
    concept.add_argument("--out", required=True, type=Path, help="new folder outside the design")
    questions = commands.add_parser(
        "checklist", help="the questions an agent settles before modelling and asks in review: list, add, switch off or on"
    )
    questions.add_argument("action", nargs="?", choices=["add", "off", "on", "remove", "reset"])
    questions.add_argument("value", nargs="?", help="the question to add, or the id of the one to change")
    questions.add_argument("--review", action="store_true", help="add the question to the review, not the planning")
    questions.add_argument("--json", action="store_true", help="print every question, on or off, as JSON")
    questions.add_argument("--agent", action="store_true", help="print the questions in force as an agent reads them")
    plan = commands.add_parser("plan", help="print the design in plain words: its purpose, pieces and joins")
    plan.add_argument("design", type=Path)
    validate = commands.add_parser("validate", help="check the design files without building geometry")
    validate.add_argument("design", type=Path)
    view = commands.add_parser("view", help="serve a local 3D viewer for the last build")
    view.add_argument("design", type=Path)
    view.add_argument("--port", type=int, default=8123)
    gears = commands.add_parser("gears", help="size a spur pair, compound train or fixed-ring planetary drive")
    gears.add_argument("--kind", choices=["pair", "compound", "planetary"], default="pair")
    gears.add_argument("--driver", type=int, required=True, help="first driver or sun tooth count")
    gears.add_argument("--driven", type=int, required=True, help="first driven gear or planet tooth count")
    gears.add_argument("--pinion", type=int, help="compound second-stage pinion tooth count")
    gears.add_argument("--output", type=int, help="compound output tooth count")
    gears.add_argument("--planets", type=int, help="number of evenly spaced planets")
    gears.add_argument("--module-mm", type=float, required=True)
    gears.add_argument("--face-mm", type=float, required=True)
    gears.add_argument("--bore-mm", type=float, required=True)
    gears.add_argument("--backlash-mm", type=float, required=True, help="total tangential play at pitch")
    gears.add_argument("--rpm", type=float, default=0)
    gears.add_argument("--torque-n-mm", type=float, default=0)
    gears.add_argument("--efficiency", type=float, default=1, help="forward efficiency, defaults to ideal")
    gears.add_argument("--no-load-rpm", type=float, help="motor free speed for playback")
    gears.add_argument("--stall-n-mm", type=float, help="motor stall torque for playback")
    gears.add_argument("--load-n-mm", type=float, help="resisting torque on the output for playback")
    gears.add_argument("--bending", type=Path, help="JSON object of per-mesh Lewis data and rating sources")
    gears.add_argument("--angle-deg", type=float, default=0, help="input angle for the CAD layout")
    gears.add_argument("--out", type=Path, help="new folder for editable design sources")
    transmission = commands.add_parser("transmission", help="size a pulley belt, roller chain or lead screw")
    transmission.add_argument("spec", type=Path, help="JSON transmission inputs")
    transmission.add_argument("--out", type=Path, help="new folder for editable design sources")
    arguments = parser.parse_args(argv)

    if arguments.command == "transmission":
        from tcad.transmission import generate

        try:
            print(json.dumps(generate(arguments.spec, arguments.out), indent=2, allow_nan=False))
            return 0
        except (ValueError, ArithmeticError, OSError) as error:
            print(f"error: {error}", file=sys.stderr)
            return 2

    if arguments.command == "gears":
        from tcad.gear_system import generate

        try:
            print(json.dumps(generate(arguments), indent=2, allow_nan=False))
            return 0
        except (ValueError, OSError) as error:
            print(f"error: {error}", file=sys.stderr)
            return 2

    if arguments.command == "structures":
        from tcad.structural_study import run, schema

        if arguments.schema:
            if arguments.step or arguments.html:
                parser.error("--step and --html require a study file")
            print(json.dumps(schema(arguments.schema), indent=2))
            return 0

        try:
            result = run(arguments.study, arguments.step, arguments.html)
            print(json.dumps(result, indent=2, allow_nan=False))
        except (OSError, ValueError, ArithmeticError) as error:
            print(f"error: {error}", file=sys.stderr)
            return 2
        if arguments.require_pass and result.get("screening_verdict") != "passed":
            return 1
        comparisons = result.get("displacement_comparisons", [])
        return 0 if result["elastic_crosscheck"]["within_tolerance"] and all(
            item["within_tolerance"] for item in comparisons
        ) else 1
    if arguments.command == "guide":
        templates = Path(__file__).parent / "templates"
        topics = ("AGENTS", *GUIDES) if arguments.topic == "all" else (arguments.topic or "AGENTS",)
        print(checklist.fill("\n".join((templates / f"{topic}.md").read_text(encoding="utf-8") for topic in topics)))
        return 0
    if arguments.command == "checklist":
        try:
            return _checklist(arguments)
        except checklist.ChecklistError as error:
            print(f"error: {error}", file=sys.stderr)
            return 2
    if arguments.command == "build":
        return _build(arguments)

    from tcad.pipeline import BUILD_DIR, write_brief
    from tcad.schema import SchemaError, load_design

    try:
        if arguments.command == "check-repair":
            from tcad.travel_repair import check_repair
            try:
                result = check_repair(arguments.original, arguments.candidate, friction_joint=arguments.friction_joint,
                                      replacement=arguments.replacement_drive, retainer=arguments.retainer)
            except (ValueError, OSError, KeyError, TypeError, SchemaError) as error:
                raise SchemaError(f"Cannot compare repairs: {error}") from error
            print(json.dumps(result, allow_nan=False, indent=2))
            return 0 if result["recovered"] else 1
        if arguments.command == "redesign":
            from tcad.redesign import redesign

            if arguments.agent == []:
                raise SchemaError("Provide a designer command after --agent")
            live = arguments.proposals is None and not arguments.agent
            try:
                channel = arguments.proposals.open("rb") if arguments.proposals else contextlib.nullcontext(
                    sys.stdin.buffer if live else None
                )
                with channel as replies:
                    result = redesign(arguments.design, arguments.out, arguments.piece, arguments.attempts,
                                      replies, live=live, agent=arguments.agent, require_visual=arguments.require_visual)
            except (OSError, RuntimeError, ValueError) as error:
                raise SchemaError(f"redesign failed: {error}") from error
            print(json.dumps({"event": "result", **result}, allow_nan=False))
            return 0 if result["selected"] else 1
        if arguments.command == "concept":
            from tcad.completion import preview_concept

            try:
                preview = preview_concept(arguments.design, arguments.out)
            except (OSError, RuntimeError, ValueError) as error:
                raise SchemaError(f"Concept preview failed: {error}") from error
            print(json.dumps(preview, indent=2, allow_nan=False))
            return 0 if preview["views"] and preview["checks"] != "failed" else 1
        if arguments.command == "complete":
            from tcad.completion import complete_design

            try:
                result = complete_design(arguments.design, arguments.out)
            except (OSError, RuntimeError, ValueError) as error:
                raise SchemaError(f"completion failed: {error}") from error
            print(json.dumps(result, indent=2, allow_nan=False))
            return 0 if result["selected"] else 1
        if arguments.command == "export":
            from tcad.manufacturing import export_package

            try:
                verdict = export_package(arguments.design, arguments.out, require_pass=arguments.require_pass,
                                         require_visual=arguments.require_visual)
            except (OSError, RuntimeError, ValueError) as error:
                raise SchemaError(f"export failed: {error}") from error
            print(f"{arguments.out} | Checks {verdict}. Read ASSEMBLY.txt before making anything.")
            return 0
        if arguments.command == "init":
            init_design(arguments.design, arguments.name)
            print(f"created {arguments.design}; run `tcad build {arguments.design}` to check it")
            return 0
        if arguments.command == "parts":
            from tcad.hardware_catalog import search_parts

            matches = list(search_parts(" ".join(arguments.query)))
            if arguments.json:
                print(json.dumps(matches))
            else:
                for item in matches:
                    print(item.get("description") or f"{item['id']}: {item['name']}")
                    for mate in item.get("nominal_mates", []):
                        ends = f" ({', '.join(mate['ends'])})" if mate["ends"] else ""
                        print(f"  Nominal match {mate['id']}{ends} - {mate['placement']}")
            return 0
        if arguments.command == "add":
            from tempfile import TemporaryDirectory
            from tcad.hardware_catalog import generated_parts, materialize

            source = arguments.source
            key = source.as_posix()
            if source.exists():
                identifier = add_piece(arguments.design, source)
            elif node := catalog().get(key):
                identifier = add_piece(arguments.design, node.directory)
            elif entry := next((entry for entry in generated_parts() if entry[0]["id"] == key), None):
                with TemporaryDirectory() as tmp:
                    identifier = add_piece(arguments.design, materialize(Path(tmp), *entry))
            else:
                raise SchemaError(f"{source}: no such folder, and not a part in the library (see `tcad parts`)")
            if arguments.json:
                from tcad.shaft_catalog import recommendations
                node = load_design(arguments.design).by_id()[identifier]
                print(json.dumps(dict(id=identifier, directory=str(node.directory), manifest=str(node.directory / "subsystem.yaml"),
                                      catalog=node.spec.bought.catalog if node.spec.bought else None,
                                      **recommendations(node.spec))))
                return 0
            print(f"added {identifier}; put it in place with a connection such as `put: {identifier}` and `onto: <piece>`")
            if key.startswith("shaft/") and not source.exists():
                from tcad.shaft_catalog import mates
                print("Nominal matches (verify placement): " + ", ".join(row["id"] for row in mates(key)))
            return 0
        tree = load_design(arguments.design)
        if arguments.command == "visual":
            from tcad.pipeline import stale
            from tcad.visual_review import Review, review_build
            try:
                last = json.loads((tree.root / BUILD_DIR / "report.json").read_bytes())
                if stale(tree, last):
                    raise SchemaError("Rebuild before reviewing changed geometry.")
                result = review_build(tree, last, submission=arguments.submit, invoke=not arguments.submit)
                print(json.dumps({**result, "review_schema": Review.model_json_schema()}, indent=2))
                return 1 if result["status"] in ("issues", "unavailable") else 0
            except Exception as error:
                raise SchemaError(f"Visual review unavailable: {error}") from error
        if arguments.command == "objectives":
            from tcad import objectives

            if arguments.move_connector is not None or arguments.to_mm is not None:
                if not arguments.move_connector or not arguments.to_mm or arguments.accept is not None or arguments.reason is not None:
                    raise SchemaError("Use --move-connector and --to-mm together, separately from --accept")
                objectives.move_connector(tree, arguments.move_connector, arguments.to_mm)
                write_brief(tree)
            if (arguments.accept is None) != (arguments.reason is None):
                raise SchemaError("Use --accept and --reason together")
            if arguments.accept is not None:
                objectives.accept(tree, arguments.accept, arguments.reason)
                write_brief(tree)
            print(json.dumps(objectives.inspect(tree), indent=2))
            return 0
        if arguments.command == "view":
            from tcad.view import make_server

            if not (tree.root / BUILD_DIR / "model.glb").is_file():
                raise SchemaError(f"{arguments.design}: no build yet, run `tcad build` first")
            server = make_server(arguments.design, arguments.port)
            print(f"viewer at http://127.0.0.1:{server.server_port}/ (Ctrl+C to stop)", flush=True)
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass
            return 0
        if arguments.command == "context":
            print(json.dumps(selection_context(tree, arguments.entity), indent=2))
        elif arguments.command == "plan":
            from tcad import objectives
            from tcad.pipeline import criteria

            if not (tree.root / BUILD_DIR / "state.json").exists() and objectives.read(tree) is None:
                objectives.baseline(tree, {}, criteria(tree), False)
            listed = checklist.items()
            write_brief(tree, listed)
            print(design_plan(tree, listed))
        else:
            write_brief(tree)
            print(f"{tree.spec.id}: {len(tree.walk())} subsystems, {len(tree.spec.connections)} connections, files are valid")
        return 0
    except SchemaError as error:
        print(f"error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
