"""Ensure Vulkan command reuse never leaks a prior seed's output."""
import os
import re
from pathlib import Path
import subprocess
import sys


def main():
    exe, models, reference = sys.argv[1:]
    env = dict(os.environ, AVATELIER_HAIRDECK_PROFILE="1")
    env.pop("AVATELIER_HAIRDECK_NO_REPLAY", None)
    path = Path(reference).with_name("hairdeck-cache.glb")
    result = subprocess.run([exe, models, "generate", str(path), "4", "71", "7"],
                            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, check=True)
    if path.with_name("hairdeck-cache-7.glb").read_bytes() != Path(reference).read_bytes():
        raise RuntimeError("Reused model differs from standalone seed 7")
    if path.with_name("hairdeck-cache-71.glb").read_bytes() == Path(reference).read_bytes():
        raise RuntimeError("Distinct seeds produced identical output")
    lines = result.stdout.splitlines()
    # Two seeds of four steps each run before the decoder is loaded.
    pages = re.findall(rb"weight_pages=(\d+) staging_pages=(\d+)", result.stdout)[:8]
    if len(pages) != 8 or int(pages[0][1]) == 0:
        raise RuntimeError("Missing initial weight upload")
    if any(count != pages[0][0] or staging != b"0" for count, staging in pages[1:]):
        raise RuntimeError("DiT weights were not reused across steps and seeds")
    if not any(b"replays " in line and b"replays 0," not in line for line in lines):
        raise RuntimeError("No Vulkan command buffers were replayed")


if __name__ == "__main__":
    main()
