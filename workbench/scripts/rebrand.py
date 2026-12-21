"""Renames the product in the apps from the upstream name to ours.

Run from the repository root, again after every upstream merge:

    python workbench/scripts/rebrand.py snapshot <dir>   # 1. keep the catalogs as they are now
    python workbench/scripts/rebrand.py source           # 2. rewrite the name in source text
    (run `gt generate` in each app listed in CATALOG_DIRS)  3. new catalog keys for the new text
    python workbench/scripts/rebrand.py catalogs <dir>   # 4. carry the old translations to the new keys

Catalog keys are hashes of the source text, so step 3 alone would drop every translation of a
renamed string. Translator notes (`context`) are part of the hash and are never shown, so step 2
leaves them alone; that keeps strings whose text does not change on their old key.
"""
import json
import pathlib
import re
import shutil
import subprocess
import sys

OLD, NEW = "T3 Code", "Alberti"
SOURCE_ROOTS = [
    "apps/web",
    "apps/desktop",
    # The server and the packages hold what agents are told: instructions, tool descriptions and
    # error text, plus the recorded conversations and evals that expect that wording.
    "apps/server",
    "packages",
    "evals",
]
# Tests where the old name is sample data (a thread title, a dictated phrase, a provider's tool
# prefix), not the product's own wording.
SKIPPED_FILES = {
    "packages/shared/src/paletteSearch.test.ts",
    "packages/shared/src/speech.test.ts",
    "apps/server/src/speech/SpeechService.test.ts",
    "packages/shared/src/t3McpToolPresentation.test.ts",
}
CATALOG_DIRS = ["apps/web/src/i18n/translations", "apps/desktop/src/i18n/translations", "apps/mobile/src/i18n/translations"]
TEXT_SUFFIXES = {".ts", ".tsx", ".js", ".mjs", ".cjs", ".json", ".ndjson", ".html", ".css", ".svg", ".xml", ".nsh", ".md", ".webmanifest"}
CONTEXT_NOTE = re.compile(r"""(context\s*[:=]\s*\{?\s*)(["'`])((?:(?!\2).)*)\2""")
ARTICLE = re.compile(r"\b([Aa]) " + re.escape(OLD))
HOLD = "\x00brand\x00"
# Upstream also calls the product plain "T3" in prose ("a T3 thread", "T3's tools"). Only prose is
# renamed: its other products (T3 Connect, T3 Chat), the workflow scripts' `T3` object, headers such
# as T3-Mode and every identifier keep the name.
OTHER_PRODUCTS = r"(?:Connect|Chat|Tools|Data|OpenCode)\b"
SHORT_OLD = "T3"
SHORT = re.compile(
    r"\bT3(?='s\b|-(?:owned|managed|launched)\b| (?:[a-z]|MCP\b|Server\b)|[.,](?:[ \"'`]|\\n|$))", re.MULTILINE
)
SHORT_ARTICLE = re.compile(r"\b([Aa]) (?=T3 (?:[a-z]|MCP\b|Server\b))")
# Translations put other words around the name, so there it is any "T3" standing by itself.
SHORT_TRANSLATED = re.compile(r"(?<![\w.-])T3(?![\w-]|\.\w| (?:Code|" + OTHER_PRODUCTS + r"))")
SHORT_HOLD = "\x00short\x00"


def rename(text, english=True):
    if english:
        text = ARTICLE.sub(lambda m: f"{m.group(1)}n {NEW}", text)
    # Form-encoded copies of the name, as tests write them in expected request bodies.
    for encoded in (OLD.replace(" ", "+"), OLD.replace(" ", "%20")):
        text = text.replace(encoded, NEW)
    text = text.replace(OLD, NEW)
    if english:
        return SHORT.sub(NEW, SHORT_ARTICLE.sub(lambda m: f"{m.group(1)}n ", text))
    return SHORT_TRANSLATED.sub(NEW, text)


def rename_source(text):
    held = CONTEXT_NOTE.sub(lambda m: m.group(0).replace(OLD, HOLD).replace(SHORT_OLD, SHORT_HOLD), text)
    return rename(held).replace(HOLD, OLD).replace(SHORT_HOLD, SHORT_OLD)


def source_files():
    listed = subprocess.run(
        ["git", "ls-files", "-co", "--exclude-standard", "--", *SOURCE_ROOTS], capture_output=True, text=True, check=True
    ).stdout.splitlines()
    for name in listed:
        path = pathlib.Path(name)
        if path.as_posix() in SKIPPED_FILES:
            continue
        if path.suffix in TEXT_SUFFIXES and "i18n/translations" not in path.as_posix() and path.is_file():
            yield path


def rewrite_source():
    changed = 0
    for path in source_files():
        before = path.read_bytes().decode("utf-8")
        after = rename_source(before)
        if after != before:
            path.write_bytes(after.encode("utf-8"))
            changed += 1
    print(f"renamed in {changed} files")


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def carry_catalogs(snapshot):
    for directory in CATALOG_DIRS:
        current, kept = pathlib.Path(directory), snapshot / directory
        english_before, english_now = load(kept / "en.json"), load(current / "en.json")
        retired = {}
        for key, value in english_before.items():
            if key not in english_now:
                retired.setdefault(rename(json.dumps(value, ensure_ascii=False)), []).append(key)
        fresh = [key for key in english_now if key not in english_before]
        moves = {key: retired.get(json.dumps(english_now[key], ensure_ascii=False), []) for key in fresh}
        unmatched = [key for key, sources in moves.items() if not sources]
        if not fresh:
            print(f"{directory}: no new keys; run `gt generate` in the app first")
            continue
        for path in sorted(current.glob("*.json")):
            if path.name == "en.json":
                continue
            before, now = load(kept / path.name), load(path)
            for key, sources in moves.items():
                translated = [before[s] for s in sources if s in before and before[s] != english_before[s]]
                if translated:
                    now[key] = json.loads(rename(json.dumps(translated[0], ensure_ascii=False), english=False))
            path.write_text(json.dumps(now, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
        print(f"{directory}: {len(fresh)} new keys, {len(fresh) - len(unmatched)} carried over, {len(unmatched)} left as written")


command = sys.argv[1] if len(sys.argv) > 1 else ""
if command == "source":
    rewrite_source()
elif command == "snapshot":
    for directory in CATALOG_DIRS:
        shutil.copytree(directory, pathlib.Path(sys.argv[2]) / directory, dirs_exist_ok=True)
elif command == "catalogs":
    carry_catalogs(pathlib.Path(sys.argv[2]))
else:
    sys.exit(__doc__)
