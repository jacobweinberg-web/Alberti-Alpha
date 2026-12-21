import json
import subprocess
import sys
from pathlib import Path

import pytest

from tcad.checklist import PLAN_LINE, REVIEW_LINE
from tcad.cli import init_design, main

BUILT_IN_PLAN = ["purpose", "work", "size", "pieces", "joins", "hold", "made", "risk"]


@pytest.fixture
def home(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    monkeypatch.setenv("ALBERTI_HOME", str(tmp_path / "alberti"))
    return tmp_path / "alberti"


def listed(capsys: pytest.CaptureFixture[str]) -> dict[str, dict]:
    capsys.readouterr()
    assert main(["checklist", "--json"]) == 0
    return {item["id"]: item for item in json.loads(capsys.readouterr().out)["items"]}


def test_with_no_file_every_built_in_question_is_on_and_nothing_is_written(home: Path, capsys: pytest.CaptureFixture[str]) -> None:
    items = listed(capsys)
    assert [identifier for identifier, item in items.items() if item["section"] == "plan"] == BUILT_IN_PLAN
    assert all(item["on"] and not item["own"] for item in items.values())
    assert not home.exists()


def test_add_switch_remove_and_reset_round_trip(home: Path, capsys: pytest.CaptureFixture[str]) -> None:
    assert main(["checklist", "add", "Can it fold flat for storage?", "--json"]) == 0
    added = json.loads(capsys.readouterr().out)["added"]
    assert main(["checklist", "add", "Can it fold flat for storage?", "--review"]) == 0
    items = listed(capsys)
    assert items[added] == {"section": "plan", "id": added, "on": True, "own": True,
                            "title": "Can it fold flat for storage?", "text": "Can it fold flat for storage?"}
    assert items[f"{added}-2"]["section"] == "review"

    for identifier in ("risk", added):
        assert main(["checklist", "off", identifier]) == 0
        assert not listed(capsys)[identifier]["on"]
        assert main(["checklist", "on", identifier]) == 0
        assert listed(capsys)[identifier]["on"]

    assert main(["checklist", "remove", "risk"]) == 2
    assert "built in" in capsys.readouterr().err
    assert main(["checklist", "off", "nope"]) == 2
    assert "purpose, work, size" in capsys.readouterr().err
    assert main(["checklist", "remove", added]) == 0
    assert added not in listed(capsys)

    previous = (home / "checklist.json").read_text(encoding="utf-8")
    assert main(["checklist", "reset"]) == 0
    assert not (home / "checklist.json").exists()
    assert [path.read_text(encoding="utf-8") for path in home.glob("checklist.before-reset-*.json")] == [previous]
    assert f"{added}-2" not in listed(capsys)


def test_the_agent_reads_only_the_questions_in_force_and_designs_follow_edits(home: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    init_design(tmp_path / "lamp", None)
    copied = (tmp_path / "lamp" / "AGENTS.md").read_text(encoding="utf-8")
    assert PLAN_LINE in copied and REVIEW_LINE in copied
    assert "What could make it fail" not in copied

    assert main(["checklist", "add", "Can it fold flat for storage?"]) == 0
    assert main(["checklist", "off", "risk"]) == 0
    assert not listed(capsys)["risk"]["on"]
    for command in (["guide"], ["checklist", "--agent"]):
        assert main(command) == 0
        text = capsys.readouterr().out
        assert "\n8. Can it fold flat for storage?" in text
        assert "What could make it fail" not in text
        assert PLAN_LINE not in text and REVIEW_LINE not in text


def test_an_unreadable_file_falls_back_to_the_built_in_questions_and_is_kept_aside(home: Path, capsys: pytest.CaptureFixture[str]) -> None:
    home.mkdir()
    (home / "checklist.json").write_text('{"off": [', encoding="utf-8")
    assert main(["checklist", "--json"]) == 0
    printed = capsys.readouterr()
    assert all(item["on"] for item in json.loads(printed.out)["items"])
    assert "could not be read" in printed.err
    assert (home / "checklist.json").read_text(encoding="utf-8") == '{"off": ['

    assert main(["checklist", "off", "risk"]) == 0
    assert [path.read_text(encoding="utf-8") for path in home.glob("checklist.unreadable-*.json")] == ['{"off": [']
    assert json.loads((home / "checklist.json").read_text(encoding="utf-8")) == {"off": ["risk"]}


def test_the_checklist_and_the_guide_never_load_the_geometry_kernel(home: Path) -> None:
    # It takes seconds, and the app asks for the checklist on a click and agents read the guide first.
    script = (
        "import contextlib, io, sys, tcad, tcad.checklist\n"
        "from tcad.cli import main\n"
        "with contextlib.redirect_stdout(io.StringIO()):\n"
        "    assert main(['checklist', '--json']) == main(['checklist', '--agent']) == main(['guide']) == 0\n"
        "print(sorted({'build123d', 'OCP'} & {name.split('.')[0] for name in sys.modules}))\n"
    )
    loaded = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, check=True).stdout
    assert loaded == "[]\n"


def test_fields_from_a_newer_engine_survive_a_change(home: Path) -> None:
    home.mkdir()
    newer = {"theme": "dark", "off": [], "own": [{"id": "fold", "section": "plan", "text": "Fold?", "weight": 3},
                                                 {"id": "later", "section": "build", "text": "Later?"}]}
    (home / "checklist.json").write_text(json.dumps(newer), encoding="utf-8")
    assert main(["checklist", "off", "fold"]) == 0
    saved = json.loads((home / "checklist.json").read_text(encoding="utf-8"))
    assert saved == {**newer, "own": [{**newer["own"][0], "on": False}, newer["own"][1]]}
