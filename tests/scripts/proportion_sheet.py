"""Render the 40 built-in body variants from the mannequin CLI (numpy, Pillow)."""
import argparse
import csv
import json
import struct
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

AGES = ("toddler", "child", "teen", "adult", "senior")
STYLES = ("natural", "anime", "heroic", "chibi")
SEXES = ("male", "female")


def read_glb(path):
    """Access the packed arrays and bind joints produced by Avatelier."""
    data = path.read_bytes()
    size = struct.unpack_from("<I", data, 12)[0]
    doc = json.loads(data[20:20 + size])

    def array(i):
        accessor = doc["accessors"][i]
        dtype = {5126: "<f4", 5125: "<u4", 5123: "<u2"}[accessor["componentType"]]
        width = {"VEC3": 3, "VEC4": 4, "SCALAR": 1, "MAT4": 16}[accessor["type"]]
        def stream(part, kind, count):
            view = doc["bufferViews"][part["bufferView"]]
            start = 28 + size + view.get("byteOffset", 0) + part.get("byteOffset", 0)
            return np.frombuffer(data, kind, count, start)
        if "bufferView" in accessor:
            values = stream(accessor, dtype, accessor["count"] * width).reshape(-1, width)
        else:
            values = np.zeros((accessor["count"], width), dtype=dtype)
        if "sparse" in accessor:
            patch = accessor["sparse"]
            kind = {5121: "u1", 5123: "<u2", 5125: "<u4"}[patch["indices"]["componentType"]]
            ids = stream(patch["indices"], kind, patch["count"])
            values = values.copy()
            values[ids] = stream(patch["values"], dtype, len(ids)*width).reshape(-1, width)
        return values

    joints = {}

    def walk(index, parent):
        node = doc["nodes"][index]
        pos = parent + np.array(node["translation"]) * 1000
        joints[node["name"]] = pos
        for child in node.get("children", []):
            walk(child, pos)

    walk(doc["skins"][0]["joints"][0], np.zeros(3))
    return doc, array, joints


def surface(path):
    doc, array, joints = read_glb(path)
    primitive = doc["meshes"][0]["primitives"][0]
    points = array(primitive["attributes"]["POSITION"]) * 1000
    faces = array(primitive["indices"]).reshape(-1, 3)
    return points, faces, joints


def fragments(xy, faces):
    """Yield covered pixel coordinates, triangle indices and barycentric weights."""
    for start in range(0, len(faces), 32000):
        # Screen Y points down, reversing the front-facing winding.
        tri = xy[faces[start:start + 32000]]
        lo = np.ceil(tri.min(1)).astype(int)
        size = np.maximum(0, np.floor(tri.max(1)).astype(int) - lo + 1)
        counts = size.prod(1)
        i = np.repeat(np.arange(len(tri)), counts)
        k = np.arange(len(i)) - (counts.cumsum() - counts)[i]
        x = lo[i, 0] + k % size[i, 0]
        y = lo[i, 1] + k // size[i, 0]
        a, b, c = tri.transpose(1, 0, 2)
        b, c = b - a, c - a
        det = b[:, 0] * c[:, 1] - b[:, 1] * c[:, 0]
        dx, dy = x - a[i, 0], y - a[i, 1]
        u = dx * c[i, 1] - dy * c[i, 0]
        v = dy * b[i, 0] - dx * b[i, 1]
        ok = (det[i] < 0) & (u <= 0) & (v <= 0) & (u + v >= det[i])
        yield x[ok], y[ok], start + i[ok], u[ok] / det[i[ok]], v[ok] / det[i[ok]]


def silhouette(points, faces, scale):
    # Orthographic triangle coverage at twice the final resolution.
    xy = points[:, :2] * [scale * 2, -scale * 2] + [240, 810]
    mask = np.zeros((816, 480), dtype=np.uint8)
    for x, y, *_ in fragments(xy, faces):
        mask[y, x] = 255
    return Image.fromarray(mask).resize((240, 408), Image.Resampling.LANCZOS)


def body_command(cli):
    command = [cli]
    if Path(cli).stem == "avatelier":
        command.append("body")
    return command


def render(cli, variant, directory):
    sex, age, style = variant
    with tempfile.TemporaryDirectory(dir=directory) as temp:
        path = Path(temp) / "model.glb"
        subprocess.run([*body_command(cli), "--preset", sex, "--age", age, "--style", style,
                        "--toes", "--fingers", "--detailed", "--glb", path], check=True)
        points, faces, joints = surface(path)
    height = joints["crown"][1]
    target = (height - joints["head"][1]) * .134 / .118
    x, y, z = points.T
    depth = height - y
    chin = depth[(abs(x) < .04 * target) & (z > .30 * target) & (depth < 1.06 * target)].max()
    head_width = np.ptp(x[depth < .8 * target])
    arm = sum(np.linalg.norm(joints[a + ".L"] - joints[b + ".L"])
              for a, b in (("shoulder", "elbow"), ("elbow", "wrist")))
    values = (height, height / target, height / chin, joints["hip.L"][1] / height,
              arm / height, np.ptp(x) / height, np.ptp(z[y < .05 * height]) / height, head_width / chin)
    return silhouette(points, faces, .22), [*variant, *(round(float(v), 4) for v in values)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cli", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--font", type=Path, help="Use Chinese labels with this Chinese font file")
    opts = parser.parse_args()
    if opts.jobs < 1 or opts.output.suffix.lower() != ".png":
        parser.error("Use a positive worker count and a .png output path")
    cn = bool(opts.font)
    font = lambda size: ImageFont.truetype(str(opts.font), size) if cn else ImageFont.load_default(size=size)
    sheet = Image.new("RGB", (2540, 2020), "#f5f7f8")
    draw = ImageDraw.Draw(sheet)
    ink = "#203e52"
    colors = ("#35536b", "#227874")
    draw.text((30, 22), "角色比例  /  同一身高标尺" if cn else "Body proportions  /  Shared height scale",
              ink, font(34))
    for i, age in enumerate(AGES):
        label = ("幼儿", "儿童", "青少年", "成人", "老年")[i] if cn else age.title()
        draw.text((380 + i * 480, 100), label, ink, font(27), anchor="mm")
    for j, sex in enumerate(SEXES):
        label = ("男性", "女性")[j] if cn else sex.title()
        draw.text((2100 + 200 * j, 42), label, colors[j], font(26), anchor="mm")
    variants = [(sex, age, style) for style in STYLES for age in AGES for sex in SEXES]
    opts.output.parent.mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(opts.jobs) as pool, opts.output.with_suffix(".csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["preset", "age", "style", "height_mm", "target_heads", "measured_heads",
                         "hip_fraction", "arm_fraction", "span_fraction", "foot_fraction", "head_aspect"])
        for i, (mask, row) in enumerate(pool.map(lambda args: render(opts.cli.resolve(), args, opts.output.parent), variants)):
            writer.writerow(row)
            j, k = divmod(i, 10)
            left, top = 140 + k * 240, 126 + j * 471
            if not k:
                label = ("自然", "动漫", "英雄", "Q版")[j] if cn else STYLES[j].title()
                draw.text((68, top + 245), label, ink, font(24), anchor="mm")
                draw.line((140, top + 407, 2539, top + 407), "#aec3cc", 2)
            sheet.paste(colors[k % 2], (left, top, left + 240, top + 408), mask)
            label = f"{row[3] / 10:.0f} cm  /  {row[5]:.2f}" + (" 头身" if cn else " heads")
            draw.text((left + 120, top + 434), label, colors[k % 2], font(19), anchor="mm")
    sheet.save(opts.output)


if __name__ == "__main__":
    main()
