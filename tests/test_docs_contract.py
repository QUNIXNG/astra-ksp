"""Contract tests between the shipped documentation and the tool registry.

The playbooks, the lessons file and docs/ are written by hand and grow faster than the tools change
shape, so a reference can quietly outlive the tool it names. These tests point the drift at a failing
assertion instead of at the AI mid-flight:

* every ``tool_name(`` written in the docs must be a registered tool;
* ``docs/TOOLS.md`` must be exactly what ``astra tools --markdown`` prints.

Parameter and field names are covered transitively: TOOLS.md is generated from the registered
signatures, so a renamed argument shows up as a diff here.
"""

import re
from pathlib import Path

from astra import registry
from astra.cli import _tools_markdown

ROOT = Path(__file__).resolve().parents[1]
# knowledge/ is written for the crew, so a name in call position there is always a tool call.
# docs/ is not: ARCHITECTURE.md names Python helpers (`ksp()`) and BRIDGE_API.md names HTTP
# endpoints (`save(`, `launch_vessel(`), which are not tools. docs/TOOLS.md is covered wholesale.
DOC_DIRS = ("knowledge",)
TOOLS_MD = ROOT / "docs" / "TOOLS.md"

# `tool_name(` — a backticked identifier in call position. Bare backticked words are left alone:
# they are just as often a parameter or a result field.
CALL_REF = re.compile(r"`([a-z][a-z0-9_]*)\(")


def _doc_files():
    for d in DOC_DIRS:
        for p in sorted((ROOT / d).rglob("*.md")):
            yield p


def _normalized(text):
    return text.replace("\r\n", "\n").replace("\r", "\n").rstrip("\n")


def test_documented_tool_calls_are_registered():
    tools = set(registry.load_all())
    stale = []
    for path in _doc_files():
        for match in CALL_REF.finditer(path.read_text(encoding="utf-8")):
            name = match.group(1)
            if name not in tools:
                stale.append(f"{path.relative_to(ROOT).as_posix()}: {name}(")
    assert not stale, "documentation calls tools that no longer exist:\n" + "\n".join(stale)


def test_tools_reference_matches_the_registry():
    generated = _normalized(_tools_markdown())
    committed = _normalized(TOOLS_MD.read_text(encoding="utf-8"))
    if generated == committed:
        return
    gen_lines = generated.split("\n")
    com_lines = committed.split("\n")
    first = next(
        (i for i, (a, b) in enumerate(zip(gen_lines, com_lines)) if a != b),
        min(len(gen_lines), len(com_lines)),
    )
    context = "\n".join(
        f"  {i + 1}: docs={com_lines[i] if i < len(com_lines) else '<eof>'!r} "
        f"registry={gen_lines[i] if i < len(gen_lines) else '<eof>'!r}"
        for i in range(max(0, first - 1), min(first + 2, max(len(gen_lines), len(com_lines))))
    )
    raise AssertionError(
        "docs/TOOLS.md is stale; regenerate it with "
        "`python -m astra tools --markdown > docs/TOOLS.md`\n"
        f"first difference at line {first + 1}:\n{context}"
    )
