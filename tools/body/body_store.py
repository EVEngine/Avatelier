"""Little-endian body templates read by src/body/reference_tables.cpp.

Files live in data/body. Each begins with an 8-byte type code. Counts are
uint32. Names are a uint16 byte length followed by UTF-8. Multi-byte numbers
are packed with no alignment padding.

  femur.bin     AVFEM01  vertices, faces, anchors (name, face, 3 float64)
  leg_bones.bin AVLEG01  named meshes: sacrum, pelvis, tibia, fibula
  skull.bin     AVSKU01  flat int16 coordinates, then part name and counts
  display_bones.bin AVDIS01  uint16 triples, then bone frames
  arm_atlas.bin AVATL01  11 x 25 x 16 float64 radial supports
"""
import array
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / "data" / "body"


def _le(typecode, values):
    buf = array.array(typecode, values)
    if sys.byteorder != "little":
        buf.byteswap()
    return buf.tobytes()


def _name(name):
    raw = str(name).encode("utf-8")
    if len(raw) > 65535:
        raise ValueError(name)
    return struct.pack("<H", len(raw)) + raw


def _triples(typecode, rows):
    flat = []
    for row in rows:
        x, y, z = row
        flat.extend((int(x), int(y), int(z)))
    return _le(typecode, flat)


def _write(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(payload)
    return path


def write_femur(vertices, faces, anchors, path=None):
    vertices, faces, anchors = list(vertices), list(faces), list(anchors)
    payload = bytearray(b"AVFEM01\x00")
    payload += struct.pack("<III", len(vertices), len(faces), len(anchors))
    payload += _triples("i", vertices)
    payload += _triples("i", faces)
    for name, face, weight in anchors:
        payload += _name(name)
        payload += struct.pack("<I3d", int(face), *(float(w) for w in weight))
    return _write(path or ROOT / "femur.bin", payload)


def write_leg(meshes, path=None):
    meshes = [(name, list(xyz), list(faces)) for name, xyz, faces in meshes]
    payload = bytearray(b"AVLEG01\x00")
    payload += struct.pack("<I", len(meshes))
    for name, xyz, faces in meshes:
        payload += _name(name)
        payload += struct.pack("<II", len(xyz), len(faces))
        payload += _triples("i", xyz)
        payload += _triples("i", faces)
    return _write(path or ROOT / "leg_bones.bin", payload)


def write_skull(parts, coords, path=None):
    parts = [(str(name), int(vertices), int(faces)) for name, vertices, faces in parts]
    coords = [int(v) for v in coords]
    expected = sum((vertices + faces) * 3 for _, vertices, faces in parts)
    if expected != len(coords):
        raise ValueError(f"skull coordinates {len(coords)} != {expected}")
    payload = bytearray(b"AVSKU01\x00")
    payload += struct.pack("<II", len(parts), len(coords))
    payload += _le("h", coords)
    for name, vertices, faces in parts:
        payload += _name(name)
        payload += struct.pack("<ii", vertices, faces)
    return _write(path or ROOT / "skull.bin", payload)


def write_display(triples, bones, path=None):
    triples = list(triples)
    bones = list(bones)
    expected = sum(int(vertices) + int(faces) for _, vertices, faces, *_rest in bones)
    if expected != len(triples):
        raise ValueError(f"display triples {len(triples)} != {expected}")
    payload = bytearray(b"AVDIS01\x00")
    payload += struct.pack("<II", len(triples), len(bones))
    payload += _triples("H", triples)
    for key, vertices, faces, origin, span, shaft in bones:
        payload += _name(key)
        payload += struct.pack(
            "<ii6dB",
            int(vertices),
            int(faces),
            *(float(v) for v in origin),
            *(float(v) for v in span),
            1 if shaft else 0,
        )
    return _write(path or ROOT / "display_bones.bin", payload)


def write_atlas(values, path=None):
    values = [float(v) for v in values]
    if len(values) != 11 * 25 * 16:
        raise ValueError(f"atlas has {len(values)} samples, expected {11 * 25 * 16}")
    payload = bytearray(b"AVATL01\x00")
    payload += struct.pack("<III", 11, 25, 16)
    payload += _le("d", values)
    return _write(path or ROOT / "arm_atlas.bin", payload)
