"""Check cold import, native mapping, index recovery and explicit bypass."""
import os
from pathlib import Path
import re
import subprocess
import sys
import uuid


def main():
    exe, models, build = sys.argv[1:]
    root = Path(build) / ("weights-" + uuid.uuid4().hex)
    env = dict(os.environ, AVATELIER_HAIRDECK_PROFILE="1",
               AVATELIER_HAIRDECK_CACHE_DIR=str(root))
    for option in ("NO_DISK_CACHE", "NATIVE_WEIGHTS", "DRIVER_ONLY"):
        env.pop("AVATELIER_HAIRDECK_" + option, None)

    def run(enabled=True):
        options = {"AVATELIER_HAIRDECK_NATIVE_WEIGHTS": "1"} if enabled else {}
        result = subprocess.run([exe, models, "check"], env={**env, **options},
                                capture_output=True, text=True)
        log = result.stdout + result.stderr
        print(log)
        if result.returncode:
            raise RuntimeError("DiT reference check failed")
        return dict(re.findall(r"(native_hits|mapped_weights|index_entries)=(\d+)", log))

    first = run()
    index, = root.glob("*.weights")
    original = index.read_bytes()
    warm = run()
    if (first["native_hits"] != "0" or warm["native_hits"] != first["index_entries"]
            or int(warm["mapped_weights"]) <= len(original)):
        raise RuntimeError("Expected large initializers to share the model mapping")
    index.write_bytes(original[:-1] + bytes([original[-1] ^ 1]))
    if run()["native_hits"] != "0" or index.read_bytes() != original:
        raise RuntimeError("Damaged index was not rebuilt")
    if run(False):
        raise RuntimeError("Weight cache bypass failed")
    for path in root.iterdir():
        path.unlink()
    root.rmdir()


if __name__ == "__main__":
    main()
