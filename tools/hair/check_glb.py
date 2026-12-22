"""Inspect the exact single-primitive GLB layout emitted by the HairDeck CLI."""
import json
import math
from pathlib import Path
import struct
import sys


def require(ok, message):
    if not ok:
        raise ValueError(message)


def check(path):
    data = path.read_bytes()
    magic, version, size, n, kind = struct.unpack_from("<4s4I", data)
    require((magic, version, size, kind) == (b"glTF", 2, len(data), 0x4E4F534A), "GLB header")
    doc = json.loads(data[20:20+n])
    size, kind = struct.unpack_from("<II", data, 20+n)
    payload = memoryview(data)[28+n:]
    require(kind == 0x004E4942 and size == len(payload) == doc["buffers"][0]["byteLength"], "binary chunk")
    primitive = doc["meshes"][0]["primitives"][0]

    def values(index, fmt, shape, component):
        accessor = doc["accessors"][index]
        view = doc["bufferViews"][accessor["bufferView"]]
        start = view.get("byteOffset", 0)
        end = start + view["byteLength"]
        require(accessor["type"] == shape and accessor["componentType"] == component, shape)
        require(0 <= start < end <= size and end-start == accessor["count"] * struct.calcsize(fmt), "range")
        return list(struct.iter_unpack(fmt, payload[start:end]))

    vertices = values(primitive["attributes"]["POSITION"], "<3f", "VEC3", 5126)
    uv = values(primitive["attributes"]["TEXCOORD_0"], "<2f", "VEC2", 5126)
    indices = values(primitive["indices"], "<I", "SCALAR", 5125)
    require(len(vertices) == len(uv) and len(vertices) % 4 == 0, "card rings")
    require(all(math.isfinite(x) for p in vertices for x in p), "positions")
    require(all(0 <= x <= 1 for p in uv for x in p), "UVs")
    require(len(indices) % 3 == 0 and all(i < len(vertices) for i, in indices), "triangles")
    print(path, len(vertices), "vertices,", len(indices)//3, "triangles")


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        check(Path(arg))
