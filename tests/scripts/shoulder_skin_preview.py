"""python tests/scripts/shoulder_skin_preview.py avatelier_shoulder_skin.exe output.gif"""
import subprocess
import sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont

source, dest = sys.argv[1:]
data = (Path(source).read_text() if source.endswith(".dat") else
        subprocess.check_output([source, "--mesh"], text=True))
faces, frames = [], {}
for line in data.splitlines():
    tag, *fields = line.split()
    if tag == "f":
        faces.append(list(map(int, fields)))
    else:
        frames.setdefault(int(fields[0]), []).append(list(map(float, fields[1:])))
faces = np.array(faces)
images = []
font = ImageFont.truetype("arial.ttf" if sys.platform == "win32" else "DejaVuSans.ttf", 30)
for angle, frame in frames.items():
    a = np.array(frame)
    im = Image.new("RGB", (2400, 950), "#101a29")
    label = ImageDraw.Draw(im)
    for col, title in enumerate(["01    SKINNING", "02    MUSCLE + FAT + SKIN", "03    SKIN DISPLACEMENT"]):
        rgb = np.full((760, 796, 3), [26, 42, 59], dtype=np.uint8)
        z = np.full(rgb.shape[:2], np.inf)
        p = a[:, :3] if col == 0 else a[:, 3:6]
        t = p[faces]
        n = np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0])
        normals = np.zeros_like(p)
        for k in range(3):
            np.add.at(normals, faces[:, k], n)
        normals /= np.maximum(1e-12, np.linalg.norm(normals, axis=1)[:, None])
        xy = (p[:, :2]-[.17, 1.32])*[1860, -1860]+[398, 380]
        light = np.clip(normals @ [-.45, .68, -.56], 0, 1)
        color = [52, 78, 108]+light[:, None]*[153, 154, 133]
        if col == 2:
            u = np.clip(a[:, 7]/5, -1, 1)[:, None]
            tint = np.where(u > 0, [255, 102, 34], [35, 140, 255])
            color = (1-abs(u))*color + abs(u)*tint
        # Barycentric shading with a depth buffer at the axillary fold.
        for f in faces[n[:, 2] < 0]:
            tri = xy[f]
            x0, y0 = np.maximum(np.ceil(tri.min(axis=0)).astype(int), 0)
            x1, y1 = np.minimum(np.floor(tri.max(axis=0)).astype(int)+1, [796, 760])
            if x1 <= x0 or y1 <= y0:
                continue
            y, x = np.mgrid[y0:y1, x0:x1]
            uv = np.stack((x, y), axis=-1)-tri[0]
            uv = uv @ np.linalg.inv(tri[1:]-tri[0])
            w = np.dstack((1-uv.sum(axis=2), uv))
            depth = w @ p[f, 2]
            hit = (w.min(axis=2) >= -1e-8) & (depth < z[y, x])
            z[y[hit], x[hit]] = depth[hit]
            rgb[y[hit], x[hit]] = w[hit] @ color[f]
        tile = Image.fromarray(rgb)
        im.paste(tile, (800*col, 90))
        label.text((800*col+32, 28), title, font=font)
    label.text((32, 878), f"LEFT LIFT    {angle}°    /    POSTERIOR", font=font)
    label.text((832, 878), "DISPLACEMENT    /    1x", font=font)
    label.text((1632, 878), "–5 mm   IN", "#64baff", font=font)
    label.text((2050, 878), "+5 mm   OUT", "#ff9050", font=font)
    images.append(im.resize((1200, 475), Image.Resampling.LANCZOS))
images[-1].save(dest+".png")
images[0].save(dest, save_all=True, append_images=images[1:]+images[-2:0:-1],
               duration=[550]+[145]*8+[1100]+[145]*8, loop=0)
