"""The questions an agent settles before modelling and asks in review: the built-in ones, with the
person's own changes on top. The person's file holds only their changes, so better built-in
wording reaches everyone."""

from __future__ import annotations

import json
import os
import re
import sys
import tempfile
import textwrap
import time
from pathlib import Path

BUILT_IN = Path(__file__).parent / "templates" / "checklist.json"
SECTIONS = ("plan", "review")

# Lines of the guide template that `tcad guide` replaces with the questions in force. A design's
# AGENTS.md keeps them as they are, so an edit to the checklist reaches designs made before it.
PLAN_LINE = "Then, for a new design or a big change, answer the planning questions `tcad checklist --agent` prints, in order."
REVIEW_LINE = "Ask it the review questions `tcad checklist --agent` prints."

RULE = "Switching a question off changes what the agent plans and reviews, never what the build checks."


class ChecklistError(ValueError):
    pass


def user_file() -> Path:
    return Path(os.environ.get("ALBERTI_HOME") or Path.home() / ".alberti") / "checklist.json"


def _read() -> tuple[dict, bool]:
    """The person's changes, and whether their file was unreadable (then there are none)."""
    path = user_file()
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            raise ValueError("not a JSON object")
        off, own = data.get("off", []), data.get("own", [])
        if not (isinstance(off, list) and all(isinstance(entry, str) for entry in off)):
            raise ValueError("`off` is not a list of ids")
        if not (isinstance(own, list) and all(
            isinstance(item, dict) and isinstance(item.get("id"), str) and isinstance(item.get("text"), str) for item in own
        )):
            raise ValueError("`own` is not a list of questions, each with an `id` and a `text`")
    except FileNotFoundError:
        return {}, False
    except (OSError, ValueError) as error:
        print(f"warning: {path} could not be read ({error}); using the built-in questions. "
              "The file is left as it is; your next change to the checklist keeps it aside.", file=sys.stderr)
        return {}, True
    return data, False


def items(data: dict | None = None) -> list[dict]:
    """Every question, in order: each section's built-in ones, then the person's own."""
    data = _read()[0] if data is None else data
    built_in = json.loads(BUILT_IN.read_text(encoding="utf-8"))
    off = set(data.get("off", []))
    own = [item for item in data.get("own", []) if item.get("section") in SECTIONS]
    listed = []
    for section in SECTIONS:
        listed += [{"section": section, "id": item["id"], "on": item["id"] not in off, "own": False,
                    "title": item["title"], "text": item["text"]} for item in built_in[section]]
        listed += [{"section": section, "id": item["id"], "on": item.get("on", True) is not False, "own": True,
                    "title": item.get("title") or item["text"], "text": item["text"]}
                   for item in own if item["section"] == section]
    return listed


def render(section: str, listed: list[dict]) -> str:
    """The questions in force in one section, numbered as an agent reads them; nothing about the rest."""
    shown = [item for item in listed if item["section"] == section and item["on"]]
    built_in = [item for item in shown if not item["own"]]
    own = [item for item in shown if item["own"]]

    def numbered(entries: list[dict], first: int) -> str:
        return "\n".join(
            textwrap.fill(f"{number}. {item['text']}", width=100, subsequent_indent=" " * len(f"{number}. "),
                          break_long_words=False, break_on_hyphens=False)
            for number, item in enumerate(entries, first)
        )

    blocks = [numbered(built_in, 1)] if built_in else []
    if own:
        blocks.append("The person added these questions of their own"
                      + (". They matter at least as much as the ones above:" if built_in else ":"))
        blocks.append(numbered(own, len(built_in) + 1))
    return "\n\n".join(blocks)


def for_agent(listed: list[dict] | None = None) -> str:
    listed = items() if listed is None else listed
    blocks = []
    if plan := render("plan", listed):
        blocks.append(f"Planning: for a new design or a big change, answer these in order.\n\n{plan}")
    if review := render("review", listed):
        blocks.append(f"Review: ask the reviewer these.\n\n{review}")
    return "\n\n".join(blocks)


def fill(template: str) -> str:
    """The guide template with the questions in force in place of the lines that point to them."""
    listed = items()
    plan, review = render("plan", listed), render("review", listed)
    return (template
            .replace(PLAN_LINE, f"Then, for a new design or a big change, answer these in order:\n\n{plan}" if plan else "")
            .replace(REVIEW_LINE, f"Ask it:\n\n{review}" if review else ""))


def _keep_aside(path: Path, why: str) -> Path:
    stamp = time.strftime("%Y%m%d-%H%M%S")
    aside, number = path.with_name(f"checklist.{why}-{stamp}.json"), 2
    while aside.exists():
        aside, number = path.with_name(f"checklist.{why}-{stamp}-{number}.json"), number + 1
    path.rename(aside)
    return aside


def _save(data: dict, unreadable: bool) -> None:
    """Write atomically. An unreadable file is moved aside first, never written over."""
    path = user_file()
    if unreadable:
        print(f"kept the unreadable checklist as {_keep_aside(path, 'unreadable')}", file=sys.stderr)
    path.parent.mkdir(parents=True, exist_ok=True)
    handle, temporary = tempfile.mkstemp(dir=path.parent, prefix=".checklist-", suffix=".tmp")
    try:
        with os.fdopen(handle, "w", encoding="utf-8") as stream:
            stream.write(json.dumps(data, indent=2, ensure_ascii=False) + "\n")
        os.replace(temporary, path)
    except BaseException:
        Path(temporary).unlink(missing_ok=True)
        raise


def _find(identifier: str, listed: list[dict]) -> dict:
    found = next((item for item in listed if item["id"] == identifier), None)
    if found is None:
        raise ChecklistError(f"no question '{identifier}'; the ids are: {', '.join(item['id'] for item in listed)}")
    return found


def add(text: str, section: str = "plan") -> str:
    """Add the person's own question; returns its id, made from its first words."""
    text = " ".join(text.split())
    if not text:
        raise ChecklistError("the question is empty")
    data, unreadable = _read()
    taken = {item["id"] for item in items(data)} | {item.get("id") for item in data.get("own", [])}
    base = "-".join(re.findall(r"\w+", text.lower())[:4])[:40].strip("-_") or "question"
    identifier, number = base, 2
    while identifier in taken:
        identifier, number = f"{base}-{number}", number + 1
    data.setdefault("own", []).append({"id": identifier, "section": section, "text": text, "on": True})
    _save(data, unreadable)
    return identifier


def switch(identifier: str, on: bool) -> None:
    data, unreadable = _read()
    if _find(identifier, items(data))["own"]:
        next(own for own in data["own"] if own["id"] == identifier)["on"] = on
    else:
        off = [entry for entry in data.get("off", []) if entry != identifier]
        data["off"] = off if on else [*off, identifier]
    _save(data, unreadable)


def remove(identifier: str) -> None:
    data, unreadable = _read()
    if not _find(identifier, items(data))["own"]:
        raise ChecklistError(f"'{identifier}' is built in, so it cannot be removed; switch it off instead: `tcad checklist off {identifier}`")
    data["own"] = [own for own in data["own"] if own["id"] != identifier]
    _save(data, unreadable)


def reset() -> Path | None:
    """Back to the built-in questions; the person's file is kept aside, never deleted."""
    path = user_file()
    return _keep_aside(path, "before-reset") if path.exists() else None
