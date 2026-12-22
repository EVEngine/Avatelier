"""Keep CMake output in an artifact and bound the Actions console diagnostics."""
from collections import deque
import os
from pathlib import Path
import re
import subprocess
import sys
import time

ERROR = re.compile(
    r"\b(?:fatal )?error(?: [A-Z]+\d+)?:|CMake Error|duplicate symbol|"
    r"undefined (?:reference|symbols?)|unresolved external symbol|"
    r"^ld: |FAILED: |ninja: error|\*\*\* .*Error \d+", re.I)
WARNING = re.compile(r"\bwarning(?: [A-Z]+\d+)?:", re.I)


def report(path, status):
    tail = deque(maxlen=15)
    context = {}
    errors = warnings = lines = through = 0
    with path.open(encoding="utf-8", errors="replace") as log:
        for lines, raw in enumerate(log, 1):
            line = raw.rstrip()[:500]
            if WARNING.search(raw):
                warnings += 1
            elif status and ERROR.search(raw):
                errors += 1
                if errors <= 20:
                    context.update(list(tail)[-2:])
                    through = lines + 3
            if lines <= through:
                context[lines] = line
            tail.append((lines, line))

    title = f"{path.stem}: exit {status}, {lines} lines, {warnings} warning lines"
    print(title)
    if status:
        context.update(tail)
        details = "\n".join(f"{n:>6} | {line}" for n, line in context.items())
        print(details)
        if summary := os.getenv("GITHUB_STEP_SUMMARY"):
            with open(summary, "a", encoding="utf-8") as out:
                out.write(f"### {title}\n\nFirst diagnostics and build tail. Full log in the build artifact.\n\n")
                for line in details.splitlines():
                    out.write("    " + line + "\n")


def main():
    path = Path(os.environ["RUNNER_TEMP"]) / "build-logs" / (sys.argv[1] + ".log")
    path.parent.mkdir(exist_ok=True)
    start = time.monotonic()
    print(f"Starting {path.stem}", flush=True)
    with path.open("wb") as log:
        proc = subprocess.Popen(["cmake", "--build", *sys.argv[2:]],
                                stdout=log, stderr=subprocess.STDOUT)
        while True:
            try:
                status = proc.wait(timeout=60)
                break
            except subprocess.TimeoutExpired:
                print(f"{path.stem} still building ({time.monotonic() - start:.0f}s)", flush=True)
    report(path, status)
    return status


if __name__ == "__main__":
    sys.exit(main())
