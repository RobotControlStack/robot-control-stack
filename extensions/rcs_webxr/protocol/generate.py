"""Generates the shared protocol files of rcs_webxr from the Python definitions.

Run from anywhere::

    python extensions/rcs_webxr/protocol/generate.py           # rewrite the generated files
    python extensions/rcs_webxr/protocol/generate.py --check   # exit 1 if a file is missing or out of date

Generated files (all checked into git, never edited by hand):

* ``protocol/fixtures/conventions.json``: reference vectors of the frame conventions
"""

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from rcs_webxr import conventions

EXTENSION_DIR = Path(__file__).resolve().parents[1]
PROTOCOL_DIR = EXTENSION_DIR / "protocol"
FIXTURES_DIR = PROTOCOL_DIR / "fixtures"


def _pretty_json(data: Any) -> str:
    """Indented JSON whose innermost objects and lists stay on one line, so diffs stay readable."""

    def render(value: Any, indent: int) -> str:
        pad = "  " * (indent + 1)
        if isinstance(value, dict) and any(isinstance(v, dict | list) and _nested(v) for v in value.values()):
            items = [f"{pad}{json.dumps(k)}: {render(v, indent + 1)}" for k, v in value.items()]
            return "{\n" + ",\n".join(items) + "\n" + "  " * indent + "}"
        if isinstance(value, list) and any(isinstance(v, dict | list) for v in value):
            items = [f"{pad}{render(v, indent + 1)}" for v in value]
            return "[\n" + ",\n".join(items) + "\n" + "  " * indent + "]"
        return json.dumps(value, allow_nan=False)

    return render(data, 0) + "\n"


def _nested(value: Any) -> bool:
    if isinstance(value, dict):
        return True
    return isinstance(value, list) and any(isinstance(v, dict | list) for v in value)


def outputs() -> dict[Path, bytes]:
    """All generated files with their content."""
    return {
        FIXTURES_DIR / "conventions.json": _pretty_json(conventions.reference_vectors()).encode(),
    }


def check(files: dict[Path, bytes]) -> list[str]:
    """Returns the generated files that are missing or differ from their expected content."""
    stale = []
    for path, content in sorted(files.items()):
        if not path.is_file() or path.read_bytes() != content:
            stale.append(str(path.relative_to(EXTENSION_DIR)))
    return stale


def write(files: dict[Path, bytes]) -> None:
    for path, content in files.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="only check that the generated files are up to date")
    args = parser.parse_args(argv)
    files = outputs()
    if args.check:
        stale = check(files)
        if stale:
            message = "\n  ".join(["out of date, run `python extensions/rcs_webxr/protocol/generate.py`:", *stale])
            sys.stderr.write(message + "\n")
            return 1
        return 0
    write(files)
    return 0


if __name__ == "__main__":
    sys.exit(main())
