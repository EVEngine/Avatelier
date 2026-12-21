"""Run python tests/scripts/slide_preview.py path/to/avatelier_slide output.gif (NumPy, Pillow)."""
import subprocess
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

faces, frames, anatomy = [], {}, {}
for line in subprocess.check_output([sys.argv[1], "--mesh"], text=True).splitlines():
    kind, *values = line.split()
    if kind == "f":
        faces.append(list(map(int, values)))
    elif kind == "a":
        anatomy.setdefault(int(values[0]), []).append(list(map(float, values[1:])))
    else:
        frames.setdefault(int(values[0]), []).append(list(map(float, values[1:])))
faces = np.array(faces)
bind = np.array(frames[0])[:, :3]
markers = [np.argmin(np.linalg.norm(bind - [x, y, -.1], axis=1))
           for x in (-.13, -.09, -.05, .05, .09, .13) for y in (1.26, 1.30, 1.34)]
images = []
font = ImageFont.truetype("arial.ttf", 29) if sys.platform == "win32" else ImageFont.load_default()
for frame, vertices in frames.items():
    im = Image.new("RGB", (2880, 840), "#101a29")
    tissue = np.array(anatomy[frame])
    tri = tissue[:, 1:].reshape(-1, 3, 3)
    norm = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    norm /= np.maximum(np.linalg.norm(norm, axis=1)[:, None], 1e-12)
    light = np.clip(norm @ [-.5, .65, -.57], 0, 1)
    tile = Image.new("RGB", (956, 720), "#18283a")
    draw = ImageDraw.Draw(tile)
    xy = (tri[:, :, :2] - [0, 1.30]) * [1750, -1750] + [478, 360]
    for i in np.argsort(-tri[:, :, 2].mean(axis=1)):
        base = np.array([255, 223, 175] if tissue[i, 0] else [234, 105, 92])
        draw.polygon([tuple(v) for v in xy[i]], tuple((base*(.48+.52*light[i])).astype(int)))
    im.paste(tile, (0, 80))
    ImageDraw.Draw(im).text((32, 22), "01    SCAPULA + MUSCLES", font=font)
    for col, points in enumerate(np.split(np.array(vertices), 2, axis=1)):
        tile = Image.new("RGB", (956, 720), "#18283a")
        draw = ImageDraw.Draw(tile)
        xy = (points[:, :2] - [0, 1.30]) * [1750, -1750] + [478, 360]
        tri = points[faces]
        norm = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
        norm /= np.linalg.norm(norm, axis=1)[:, None]
        light = np.clip(norm @ [-.5, .65, -.57], 0, 1)
        for i in np.argsort(-tri[:, :, 2].mean(axis=1)):
            if norm[i, 2] >= 0 or not 1.05 < tri[i, :, 1].mean() < 1.56:
                continue
            color = tuple(int(x) for x in np.array([41, 65, 90])+light[i]*np.array([91, 123, 124]))
            draw.polygon([tuple(v) for v in xy[faces[i]]], color, "#36576b")
        for i in markers:
            x, y = xy[i]
            if col:
                a, b = (np.array(vertices[i][:2])-[0, 1.30])*[1750, -1750]+[478, 360]
                draw.line((a, b, x, y), "white", 3)
                draw.ellipse((a-5, b-5, a+5, b+5), outline="white", width=2)
            draw.ellipse((x-7, y-7, x+7, y+7), "#ffb34c", "#442b23", 2)
        im.paste(tile, (960*(col+1), 80))
        ImageDraw.Draw(im).text((960*(col+1)+32, 22), ["02    SUPPORTED", "03    SLIDING     /     white = before slide"][col], font=font)
    images.append(im.resize((1440, 420), Image.Resampling.LANCZOS))
images[-1].save(sys.argv[2]+".png")
images[0].save(sys.argv[2], save_all=True, append_images=images[1:]+images[-2:0:-1],
               duration=[450]+[85]*11+[950]+[85]*11, loop=0)

