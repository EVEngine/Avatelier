"""Render the frontal shoulder landmark trace from shoulder_tests --trace."""
import subprocess
import sys
from math import dist
from PIL import Image, ImageDraw, ImageFont

rows = subprocess.check_output([sys.argv[1], "--trace"], text=True).splitlines()
font = ImageFont.truetype("arial.ttf", 30) if sys.platform == "win32" else ImageFont.load_default()
images = []
path = []
for row in rows[::3]:
    deg, *data = map(float, row.split())
    points = [data[i:i+3] for i in range(0, len(data), 3)]
    im = Image.new("RGB", (1680, 1260), "#101c2a")
    d = ImageDraw.Draw(im)
    for col in range(2):
        x = col*840
        def xy(p):
            return (x+65+1.34*p[0], 710-1.34*(p[1]-1380))
        fixed, sc, ac, med, tip, socket, head, elbow = map(xy, points)
        if col == 0:
            path.append(socket)
            elbow = tuple(a+b-c for a,b,c in zip(elbow,fixed,head))
            head = fixed
        d.text((x+46,35), ["01    Fixed pivot", "02    Coupled shoulder"][col], font=font)
        gap = dist(points[5], points[6 if col else 0])
        d.text((x+46,92), f"Center gap    {gap:.1f} mm", fill="#ffb677" if not col else "#71e7c3", font=font)
        d.line([sc,ac], fill="#efd6ac", width=15)
        d.polygon([ac,med,tip,socket], fill="#23576c", outline="#7fcbd4", width=4)
        d.line([head,elbow], fill="#f6daba", width=23)
        if len(path)>1:
            d.line([(u+x,v) for u,v in path],fill="#8bacc1",width=4)
        d.line([socket,head],fill="#ff786e",width=6)
        for (u,v),r,c in [(sc,10,"#efd6ac"),(ac,10,"#efd6ac"),(head,14,"#ffad65"),(elbow,14,"#efd6ac")]:
            d.ellipse((u-r,v-r,u+r,v+r),fill=c)
        u,v=socket
        d.ellipse((u-23,v-23,u+23,v+23),outline="#71e7c3",width=6)
    d.line((840,25,840,1180),fill="#324459",width=2)
    d.text((46,1190),f"Lift control   {int(deg):3}°",font=font)
    d.text((520,1190),"Ring    glenoid",font=font,fill="#71e7c3")
    d.text((1000,1190),"Dot    humeral head",font=font,fill="#ffad65")
    images.append(im.resize((840,630),Image.Resampling.LANCZOS))
images[30].save(sys.argv[2]+".png")
images[0].save(sys.argv[2],save_all=True,append_images=images[1:]+images[-2:0:-1],loop=0,
               duration=[450]+[45]*29+[700]+[45]*19+[800]+[45]*49)
