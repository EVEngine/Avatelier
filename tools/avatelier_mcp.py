#!/usr/bin/env python3
"""Start ``avatelier mcp`` for Codex and Cursor.

Both clients launch this script from the repository root. It replaces itself
with the CPU build of ``avatelier``, passing ``mcp`` and any extra arguments.
``AVATELIER_EXE`` overrides the search when set.
"""
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def candidates():
    override = os.environ.get("AVATELIER_EXE")
    if override:
        yield Path(override)
    names = ("avatelier.exe", "avatelier")
    directories = (
        ROOT / "build" / "core" / "Release",
        ROOT / "build" / "core",
        ROOT / "build" / "Release",
        ROOT / "build",
    )
    for directory in directories:
        for name in names:
            yield directory / name


def main():
    for path in candidates():
        if path.is_file():
            os.execv(path, [str(path), "mcp", *sys.argv[1:]])
    sys.stderr.write(
        "avatelier was not found. Build it with:\n"
        "  cmake -S . -B build/core -DAVATELIER_WITH_EVENGINE=OFF\n"
        "  cmake --build build/core --config Release\n"
        "Or set AVATELIER_EXE to the executable.\n"
    )
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
