"""Export matched adult GLB and quad OBJ pairs with orthographic review sheets."""
import argparse
import json
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from proportion_sheet import SEXES, fragments, read_glb

BACKGROUND = (242, 246, 248)
VIEWS = (np.eye(3), np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]]), np.diag([-1, 1, -1]))


def body_command(cli):
    command = [cli]
    if Path(cli).stem == "avatelier":
        command.append("body")
    return command


def export(cli, folder, sex):
    stem = folder / sex
    common = [*body_command(cli), "--preset", sex, "--height", "1750", "--heads", "7.5",
              "--detailed", "--fingers", "--toes", "--eye-rig"]
    with stem.with_suffix(".obj").open("wb") as file:
        subprocess.run([*common, "--quads"], stdout=file, check=True)
    subprocess.run([*common, "--focus", "1050", "--face-colors", "--brow-targets",
                    "--smile-target", "--jaw-target", "--glb", stem.with_suffix(".glb")], check=True)


def load(stem):
    doc, array, joints = read_glb(stem.with_suffix(".glb"))
    mesh = doc["meshes"][0]
    body, eyes = mesh["primitives"]
    attrs = body["attributes"]
    points = array(attrs["POSITION"]).astype(float) * 1000
    normals = array(attrs["NORMAL"]).copy()
    colors = array(attrs["COLOR_0"])
    skin = array(attrs["JOINTS_0"])[:, 0]
    faces = np.vstack([array(p["indices"]).reshape(-1, 3) for p in (body, eyes)])
    # The OBJ and GLB share the same unposed vertices. Compare before rotating eyes.
    with stem.with_suffix(".obj").open() as file:
        vertices = np.array([line.split()[1:] for line in file if line.startswith("v ")], dtype=float)
    with stem.with_suffix(".obj").open() as file:
        quads = np.array([line.split()[1:] for line in file if line.startswith("f ")], dtype=np.int64) - 1
    if quads.shape[1] != 4 or quads.min() < 0 or quads.max() >= len(points) or len(faces) != 2 * len(quads):
        raise ValueError("Unexpected quad topology")
    np.testing.assert_allclose(vertices * 1000, points, atol=.001)
    # Every directed edge must have one opposite edge across the seam.
    other = np.roll(quads, -1, axis=1)
    edges = np.sort((quads * len(points) + other).ravel())
    if np.any(np.diff(edges) == 0) or not np.array_equal(edges, np.sort((other * len(points) + quads).ravel())):
        raise ValueError("Open or non-manifold quad edge")
    target = (joints["eye.L"] + joints["eye.R"]) / 2 + [0, 0, 1050]
    for bone, index in enumerate(doc["skins"][0]["joints"]):
        node = doc["nodes"][index]
        if node["name"] not in ("eye.L", "eye.R"):
            continue
        origin = joints[node["name"]]
        q = np.array(node["rotation"])

        def rotate(a):
            return a + 2 * np.cross(q[:3], np.cross(q[:3], a) + q[3] * a)

        mask = skin == bone
        points[mask] = origin + rotate(points[mask] - origin)
        normals[mask] = rotate(normals[mask])
        if np.linalg.norm(np.cross(target - origin, rotate(np.array([0, 0, 1])))) > .001:
            raise ValueError("Eye misses fixation point")
    height = joints["crown"][1]
    length = (height - joints["head"][1]) * .134 / .118
    np.testing.assert_allclose([height, height / length], [1750, 7.5], atol=.001)
    x, y, z = points.T
    depth = height - y
    chin = depth[(abs(x) < .04 * length) & (z > .30 * length) & (depth < 1.06 * length)].max()
    np.testing.assert_allclose([y.min(), y.max(), chin], [0, height, length], atol=.01, rtol=0)
    band = (depth > 110) & (depth < 140)
    ears = {}
    for side, name in ((1, "left"), (-1, "right")):
        ear = (side * x[band & (abs(z) < 29)]).max()
        temple = (side * x[band & (z > 22) & (z < 40)]).max()
        ears[name] = ear - temple
    spans = {name: float(joints[name + ".L"][0] - joints[name + ".R"][0])
             for name in ("shoulder", "hip", "eye")}
    stats = dict(height_mm=height, heads=height / length, measured_heads=height / chin,
                 joint_spans_mm=spans, ear_projection_mm=ears, quads=len(quads),
                 joints_mm={key: value.tolist() for key, value in joints.items()},
                 expressions=mesh["extras"]["targetNames"])
    return (points, normals, colors, faces, len(array(body["indices"])) // 3), stats


def render(model, view, width):
    points, normals, colors, faces, body_count = model
    xyz = points @ view
    normals = normals @ view
    xy = xyz[:, :2] * [1, -1] + [width, 1770]
    depth = np.full((1800, 2 * width), -np.inf)
    image = np.full((*depth.shape, 3), BACKGROUND, dtype=np.uint8)
    for x, y, i, u, v in fragments(xy, faces):
        weights = np.column_stack((1 - u - v, u, v))
        z = (xyz[faces[i], 2] * weights).sum(axis=1)
        np.maximum.at(depth, (y, x), z)
        keep = depth[y, x] == z
        ids = faces[i[keep]]
        w = weights[keep, :, None]
        n = (normals[ids] * w).sum(1)
        n /= np.maximum(1e-8, np.linalg.norm(n, axis=1, keepdims=True))
        pigment = (colors[ids] * w).sum(1)
        key = np.maximum(0, n @ [-.5, .68, .54])
        rim = np.maximum(0, n @ [.85, .28, -.36])
        light = [55, 69, 82] + key[:, None] * [145, 140, 131] + rim[:, None] * [82, 88, 90] + n[:, 2:] * 21
        gloss = (i[keep] >= body_count) * 215 * np.maximum(0, n @ [-.158, .104, .9819]) ** 210
        image[y[keep], x[keep]] = np.clip(pigment ** .48 * light + gloss[:, None], 0, 255)
    size = (width, 900)
    return (Image.fromarray(image).resize(size, Image.Resampling.LANCZOS),
            Image.fromarray(np.isfinite(depth).astype(np.uint8) * 255).resize(size, Image.Resampling.LANCZOS))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cli", type=Path)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--font", type=Path, help="Chinese font for Chinese labels")
    opts = parser.parse_args()
    opts.folder.mkdir(parents=True, exist_ok=True)
    sheets = [Image.new("RGB", (2400, 1090), BACKGROUND) for _ in range(2)]
    font = ImageFont.truetype(str(opts.font), 32) if opts.font else ImageFont.load_default(size=32)
    titles = ("正面", "侧面", "背面") if opts.font else ("Front", "Side", "Back")
    stats = {}
    for j, sex in enumerate(SEXES):
        export(opts.cli.resolve(), opts.folder, sex)
        model, stats[sex] = load(opts.folder / sex)
        for i, view in enumerate(VIEWS):
            center, width = [(480, 470), (1200, 240), (1920, 470)][i]
            x = center + (2*j - 1) * width // 2
            pic, mask = render(model, view, width)
            sheets[0].paste(pic, (x - width // 2, 98))
            sheets[1].paste(("#35536b", "#227874")[j], (x - width // 2, 98, x + width // 2, 998), mask)
            for sheet in sheets:
                draw = ImageDraw.Draw(sheet)
                if j == 0:
                    draw.text((center, 52), titles[i], "#294553", font, anchor="mm")
                    if i:
                        draw.line((center-width, 30, center-width, 1060), "#bccbd2", 2)
                label = ("男性", "女性")[j] if opts.font else sex.title()
                draw.text((x, 1032), label, "#294553", font, anchor="mm")
    for sheet, name in zip(sheets, ("comparison", "silhouettes")):
        sheet.save(opts.folder / (name + ".png"))
    (opts.folder / "measurements.json").write_text(json.dumps(stats, indent=2), encoding="utf8")


if __name__ == "__main__":
    main()
