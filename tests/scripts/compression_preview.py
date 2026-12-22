"""python tests/scripts/compression_preview.py path/to/avatelier_compression output.gif"""
from pathlib import Path
import subprocess
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

faces, meshes, stats = [], {}, {}
for line in subprocess.check_output([sys.argv[1], "--mesh"], text=True).splitlines():
    tag, *values = line.split()
    if tag == "f":
        faces.append(list(map(int, values)))
    elif tag == "s":
        stats[int(values[0])] = list(map(float, values[1:]))
    else:
        meshes.setdefault(int(values[0]), []).append(list(map(float, values[1:])))
faces = np.asarray(faces)
images = []
def font(size):
    for name in ("arial.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()

big, small = font(42), font(31)
for frame, vertices in meshes.items():
    im = Image.new("RGB", (2000, 1090), "#101a28")
    draw = ImageDraw.Draw(im)
    length, area, *volume = stats[frame]
    draw.text((65, 45), "LATERAL DELTOID    /    ISOLATED COMPRESSION", fill="#c5d9eb", font=small)
    draw.text((1540, 45), f"Length   {length:.1%}", fill="#ffd59c", font=small)
    draw.line((1000, 144, 1000, 990), fill="#354656", width=2)
    for col, xyz in enumerate(np.split(np.asarray(vertices), 2, axis=1)):
        x = col*1000
        draw.text((x+65, 146), ("Axial shortening", "Volume response")[col], font=big)
        draw.text((x+65, 220), f"Volume   {volume[col]:.1%}       Mid-section   {(area if col else 1):.1%}",
                  font=small, fill="#83e2d2" if col else "#b7c9da")
        tri = xyz[faces]
        normals = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
        normals /= np.maximum(1e-10, np.linalg.norm(normals, axis=1)[:, None])
        light = np.clip(normals @ [-.32, -.58, .74], 0, 1)
        xy = xyz[:, [0, 2]]*5.6 + [x+74, 638]
        for i in np.argsort(tri[:, :, 1].mean(axis=1))[::-1]:
            color = tuple(np.round([99, 35, 46]+light[i]*np.array([148, 110, 72])).astype(int))
            draw.polygon([tuple(p) for p in xy[faces[i]]], color)
        # Trace the visible half of the same material section in both views.
        start = 1 + 24 * (((len(xyz)-2)//24)//2)
        ring = np.arange(start, start+24)
        arc = ring[np.argsort(xyz[ring, 1])[:12]]
        arc = arc[np.argsort(xyz[arc, 2])]
        draw.line([tuple(pt) for pt in xy[arc]], fill=("#e0d0bf", "#91ffe1")[col], width=5)
        for i in (0,-1):
            a,b = xy[i]
            draw.line((a, 332, a, 944), fill="#879aae", width=2)
            draw.ellipse((a-10,b-10,a+10,b+10),fill="#ffda9e")
        draw.text((x+65, 975), f"Volume change   {(volume[col]-1)*100:+.1f}%", fill="#c5d9eb", font=small)
    images.append(im.resize((1000, 545), Image.Resampling.LANCZOS))
out = Path(sys.argv[2])
images[-1].save(out.with_suffix(".png"))
images[0].save(out, save_all=True, append_images=images[1:]+images[-2:0:-1],
               duration=[550]+[65]*19+[1050]+[65]*19, loop=0)
