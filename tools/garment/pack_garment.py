"""Pack an Avatelier triangle OBJ into the Studio paint workspace."""
import math
import shutil
import struct
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw


def pack(source, folder):
    positions, coords, groups = [], [], {}
    name = "cloth"
    for line in source.read_text(encoding="utf-8-sig").splitlines():
        words = line.split()
        if not words:
            continue
        op, *args = words
        if op == "v":
            positions.append(list(map(float, args[:3])))
        elif op == "vt":
            coords.append(list(map(float, args[:2])))
        elif op == "g":
            name = args[0]
        elif op == "f":
            if len(args) != 3:
                raise ValueError("Expected triangular garment OBJ")
            for token in args:
                i, j = map(int, token.split("/")[:2])
                if not (0 < i <= len(positions) and 0 < j <= len(coords)):
                    raise ValueError("Invalid garment vertex or UV")
                groups.setdefault(name, []).append((i-1, j-1))
    cols = math.ceil(math.sqrt(len(groups)))
    if not 1 <= len(groups) <= 255:
        raise ValueError("Expected 1–255 panels")
    p = np.array(positions)
    st = np.array(coords)
    panels = [st[[j for i, j in indices]] for indices in groups.values()]
    scale = (1/cols - 16/1024) / max(np.ptp(t, axis=0).max() for t in panels)
    center = (p.min(0)+p.max(0))/2
    extent = np.ptp(p, axis=0).max()
    mask = Image.new("L", (1024, 1024))
    draw = ImageDraw.Draw(mask)
    records = []
    lines = ["v " + " ".join(map(str, v)) for v in positions]
    base = 0
    for k, ((name, indices), uv) in enumerate(zip(groups.items(), panels)):
        uv = (uv-(uv.min(0)+uv.max(0))/2)*scale
        uv[:, 1] *= -1
        uv += np.array([k % cols + .5, k // cols + .5])/cols
        uv[:, 1] += (cols-math.ceil(len(groups)/cols))/(2*cols)
        xyz = (p[[i for i, j in indices]]-center)/extent
        tri = xyz.reshape(-1, 3, 3)
        n = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        records.append(np.c_[xyz, n.repeat(3, axis=0), uv])
        lines.append("g "+name)
        lines.extend(f"vt {u} {1-v}" for u, v in uv)
        for a in range(0, len(indices), 3):
            draw.polygon([tuple(q) for q in uv[a:a+3]*1023], fill=k+1)
            lines.append("f "+" ".join(f"{indices[i][0]+1}/{base+i+1}" for i in range(a,a+3)))
        base += len(indices)
    data = np.concatenate(records).astype("<f4")
    if not np.isfinite(data).all():
        raise ValueError("Invalid geometry")
    folder.mkdir(exist_ok=True, parents=True)
    tips = Path(__file__).resolve().parents[2] / "data" / "studio" / "brushes"
    if folder.resolve() != tips.parent:
        shutil.copytree(tips, folder / "brushes", dirs_exist_ok=True)
    (folder/"garment.obj").write_text("\n".join(lines)+"\n", encoding="utf8")
    (folder/"garment.bin").write_bytes(struct.pack("<4sI", b"UV02", base)+data.tobytes()+mask.tobytes()
        +struct.pack("<4s4f", b"REST", *center, extent))


if __name__ == "__main__":
    pack(Path(sys.argv[1]), Path(sys.argv[2]))
