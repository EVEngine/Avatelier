"""python tests/scripts/elbow_preview.py path/to/avatelier_elbow output.gif"""
from collections import defaultdict
from pathlib import Path
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

src, dest = sys.argv[1:]
data = (Path(src).read_text() if src.endswith(".dat") else
        subprocess.check_output([src, "--mesh"], text=True))
faces, skin, tissue = [], defaultdict(list), defaultdict(list)
for line in data.splitlines():
    tag, *fields = line.split()
    if tag == "f":
        faces.append(list(map(int, fields)))
    else:
        (skin if tag == "v" else tissue)[int(fields[0])].append(list(map(float, fields[1:])))
faces = np.array(faces)
images = []
font = ImageFont.truetype("arial.ttf" if sys.platform == "win32" else "DejaVuSans.ttf", 28)
for angle, vertices in skin.items():
    im = Image.new("RGB", (2100, 1030), "#101a29")
    draw = ImageDraw.Draw(im)
    p = np.array(vertices)
    for col, title in enumerate(["01    UPPER ARM + FOREARM", "02    SKIN   /   TRUE SCALE", "03    NORMAL DISPLACEMENT"]):
        tri = (np.array(tissue[angle])[:,1:].reshape(-1, 3, 3) if col == 0 else p[faces, :3])
        n = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1)[:, None], 1e-12)
        light = np.clip(n @ [.61, .67, -.41], 0, 1)
        color = ([96, 39, 48]+light[:, None]*[156, 102, 77] if col == 0 else
                 [52, 78, 108]+light[:, None]*[153, 154, 133])
        if col == 0:
            types = np.array(tissue[angle])[:, 0]
            for kind, base in [(0,[209,221,216]),(2,[255,209,124])]:
                select = types == kind
                color[select] = np.array(base)*(.5+.5*light[select,None])
        if col == 2:
            d = np.clip(p[faces, 3].mean(axis=1)/4, -1, 1)[:, None]
            color = (1-abs(d))*color + abs(d)*np.where(d > 0, [255, 101, 36], [35, 140, 255])
        xy = (tri[:, :, [2, 1]] - [.13, 1.012])*[1300, -1300] + [350, 420]
        tile = Image.new("RGB", (695, 850), "#1a2a3b")
        pen = ImageDraw.Draw(tile)
        for i in np.argsort(tri[:, :, 0].mean(axis=1)):
            if n[i, 0] <= 0:
                continue
            pen.polygon(list(map(tuple, xy[i])), tuple(color[i].astype(int)))
        im.paste(tile, (col*700, 90))
        draw.text((col*700+26, 28), title, font=font)
    draw.text((26, 965), f"LEFT ELBOW     {angle} deg", font=font)
    draw.text((726, 965), f"Peak bulge     {p[:, 3].max():.2f} mm", font=font)
    draw.text((1426, 965), "-4 mm    IN", "#64baff", font=font)
    draw.text((1760, 965), "+4 mm    OUT", "#ff9050", font=font)
    images.append(im.resize((1050, 515), Image.Resampling.LANCZOS))
images[-1].save(dest+".png")
images[0].save(dest, save_all=True, append_images=images[1:]+images[-2:0:-1],
               duration=[600]+[130]*(len(images)-2)+[950]+[130]*(len(images)-2), loop=0)
