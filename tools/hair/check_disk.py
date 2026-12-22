"""Exercise disk cache reuse across independent CLI processes, including bad inputs."""
import os
from pathlib import Path
import re
import subprocess
import sys
import uuid


def main():
    exe, models, build = sys.argv[1:]
    root = Path(build) / ("test-cache-" + uuid.uuid4().hex)
    env = dict(os.environ, AVATELIER_HAIRDECK_PROFILE="1",
               AVATELIER_HAIRDECK_CACHE_DIR=str(root))
    for option in ("NO_DISK_CACHE", "DRIVER_ONLY"):
        env.pop("AVATELIER_HAIRDECK_" + option, None)

    def run(**settings):
        proc = subprocess.run([exe, models, "check-decoder"], env={**env, **settings},
                              stderr=subprocess.PIPE, check=True)
        log = proc.stderr.decode(errors="replace")
        print(log)
        return {key: float(value) for key, value in re.findall(r"(\w+)=([0-9.e+-]+)", log)}

    first = run()
    if first["disk_hits"] or first["shader_ms"] <= 0:
        raise RuntimeError("Expected an empty cache")
    path, = root.glob("*.bin")
    warm = run()
    if warm["disk_hits"] != first["pipelines"] or warm["shader_ms"] or warm["vk_saved"]:
        raise RuntimeError("Incomplete cache reuse")
    if warm["vk_loaded"] != first["vk_saved"]:
        raise RuntimeError("Driver data did not round trip")
    data = bytearray(path.read_bytes())
    data[-1] ^= 1
    path.write_bytes(data)
    if run()["disk_hits"] or run()["disk_hits"] != first["pipelines"]:
        raise RuntimeError("Corrupt cache did not recover")
    # Use a file in place of a directory to force a nonfatal save error.
    if run(AVATELIER_HAIRDECK_CACHE_DIR=str(path))["disk_hits"]:
        raise RuntimeError("Unexpected disk hit")
    path.unlink()
    root.rmdir()


if __name__ == "__main__":
    main()
