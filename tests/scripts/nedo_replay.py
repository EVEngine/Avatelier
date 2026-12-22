"""Render recorded graded skirt benchmarks as a 24 Hz animated WebP (numpy, Pillow)."""
from pathlib import Path
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

stem = sys.argv[1]
resident = len(sys.argv) == 4
labels = ["XPBD   /   18","XPBD   /   9","NeDO + XPBD   /   9"]
paths = [stem+"-"+s+".f32" for s in ("xpbd18","xpbd9","nedo9")]
if resident:
    paths[1:] = sys.argv[2:]
    labels = ["CPU   /   20 × 18", "Vulkan   /   20 × 9", "Vulkan   /   14 × 7"]
output = stem + ("-vulkan" if resident else "")
limit = 40 if resident else 15
obj = Path(stem + "-xpbd18.obj").read_text().splitlines()
n = sum(line.startswith("v ") for line in obj)
tri = np.array([[int(s.split("/")[0])-1 for s in line.split()[1:]] for line in obj if line.startswith("f ")])
data = [np.fromfile(path, "<f4").reshape(-1, n, 3) for path in paths]
assert all(a.shape == data[0].shape and np.isfinite(a).all() for a in data)
font = ImageFont.truetype("segoeuib.ttf", 19)
small = ImageFont.truetype("segoeui.ttf", 15)
frames = []
for f, group in enumerate(zip(*data)):
    im = Image.new("RGB",(1140,516),"#121923")
    draw = ImageDraw.Draw(im)
    draw.text((24,14),"AVATELIER    /    CLOTH     +     "+Path(stem).name.upper(),font=font,fill="#e7edf2")
    draw.text((1114,18),f"24 Hz replay      {f+1:02} / {len(data[0])}",anchor="ra",font=small,fill="#a6bad0")
    for col, (x,label) in enumerate(zip(group,labels)):
        cx = 190 + col*380
        draw.rounded_rectangle((cx-182,60,cx+182,468),10,fill="#1d2836")
        draw.text((cx,73),label,anchor="ma",font=font,fill="#f2f6ff")
        dist = np.linalg.norm(x-group[0],axis=1)
        if col:
            draw.text((cx,432),f"RMS  {np.sqrt(np.mean(dist**2)):.2f} mm    /    Max  {dist.max():.1f} mm",anchor="ma",font=small,fill="#d2dfeb")
        else:
            draw.text((cx,432),"Reference",anchor="ma",font=small,fill="#d2dfeb")
        p = (x-[0,670,-100]) @ np.array([[.8,.09,-.593],[0,.989,.15],[.6,-.12,.791]])
        t = p[tri]
        normal = np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])
        normal /= np.maximum(np.linalg.norm(normal,axis=1,keepdims=True),1e-9)
        light = .5+.5*np.abs(normal@[-.45,.6,.66])
        a = np.clip(dist[tri].mean(1)/limit,0,1)[:,None]
        rgb = (([82,193,217]*(1-a)+[255,144,60]*a)*light[:,None]).astype('uint8').tolist()
        points = ((t[:,:,:2]*[.345,-.345]+[cx,262])*2).round().astype(int)
        points[:,:,0]-=2*(cx-182)
        points[:,:,1]-=202
        surface = Image.new("RGB",(728,656),"#1d2836")
        painter = ImageDraw.Draw(surface)
        polys = points.reshape(-1,6).tolist()
        for i in np.argsort(t[:,:,2].mean(1)):
            painter.polygon(polys[i],fill=tuple(rgb[i]))
        im.paste(surface.resize((364,328),Image.Resampling.LANCZOS),(cx-182,101))
    draw.text((24,482),"Vertex displacement from XPBD 18",font=small,fill="#b5c6d7")
    for i in range(180):
        draw.line((310+i,489,310+i,496),fill=tuple(int(a+(b-a)*i/179) for a,b in zip([82,193,217],[255,144,60])))
    draw.text((300,482),"0",anchor="ra",font=small,fill="#b5c6d7")
    draw.text((502,482),f"{limit}+ mm",font=small,fill="#b5c6d7")
    frames.append(im)
    if f==45: im.save(output+"-preview.png")
frames[0].save(output+".webp",save_all=True,append_images=frames[1:],duration=[42,41,42]*(len(frames)//3)+[42]*(len(frames)%3),loop=0,quality=90)
