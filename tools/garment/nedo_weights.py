"""Extract only the known NeDO checkpoint's float buffers without unpickling."""
import hashlib
import io
from pathlib import Path
import sys
import zipfile

if __name__ == "__main__":
    source, target = map(Path, sys.argv[1:])
    data = source.read_bytes()
    if hashlib.sha256(data).hexdigest() != "2be06733c735120e89ad008b1a79e216290a3026db9b83d5cb6389e06b3c498f":
        raise SystemExit("Expected official 2026-12-05.pt (see docs/design/nedo.md)")
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        weights = b"".join(z.read(f"archive/data/{i}") for i in range(24))
    target.write_bytes(b"NEDO1205" + weights)
