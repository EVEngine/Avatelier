"""Render the recovered shoulder models using the same lift and camera."""
import ctypes as ct
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from kinematics import apply, bind, skeleton


def raster(directory):
    lib = Path(directory)/'raster.so'
    subprocess.run(['c++', '-std=c++17', '-O3', '-shared', '-fPIC',
                    str(Path(__file__).with_name('raster.cpp')), '-o', str(lib)], check=True)
    draw = ct.CDLL(str(lib)).draw
    array = np.ctypeslib.ndpointer
    draw.restype = None
    draw.argtypes = [ct.c_int, ct.c_int, array(np.float32, flags='C'),
                     array(np.uint8, flags='C'), array(np.float64, flags='C'),
                     ct.c_int, array(np.int32, flags='C'), ct.c_int]
    return draw


def render(draw, parts, frames, i, centre, size, scale, rear):
    w, h = size
    image = np.full((h, w, 3), [19, 28, 40], np.uint8)
    depth = np.full((h, w), -np.inf, np.float32)
    factor = scale*np.array([-1 if rear else 1, -1, -1 if rear else 1])
    for name, owner, v, faces, tint in parts:
        m = frames[owner][i]
        points = (v @ m[:3, :3].T + m[:3, 3] - centre)*factor + [w/2, h/2, 0]
        if np.any(points[:, :2].min(0) >= size) or np.any(points[:, :2].max(0) < 0):
            continue
        color = tint if owner == 'world' else {'clavicle': 0xffbe58, 'scapula': 0x59dfca,
                 'shoulder': 0xff927a}.get(owner.split('.')[0], 0xb6c6d9)
        draw(w, h, depth, image, np.ascontiguousarray(points), len(faces),
             np.ascontiguousarray(faces, dtype=np.int32), color)
    return Image.fromarray(image).resize((w//2, h//2), Image.Resampling.LANCZOS)


def main():
    obj = subprocess.check_output(['build/core/avatelier_motion', '--bind-bones'], text=True)
    j, parts, _ = bind(obj)
    lift = np.deg2rad(np.arange(181))
    pose = np.zeros((len(lift), 22, 3))
    for k, sign in enumerate((1, -1)):
        pose[:,13+k,2] = sign*(.15*lift-.45)
        pose[:,16+k,2] = sign*(lift-np.pi/2)-pose[:,13+k,2]
    ac = j['shoulder.L'] + [-.011, .020, -.018]
    board = Image.new('RGB', (1080, 650), '#131c28')
    pen = ImageDraw.Draw(board)
    font = ImageFont.truetype('DejaVuSans.ttf', 17)
    with tempfile.TemporaryDirectory() as tmp:
        draw = raster(tmp)
        for row, legacy in enumerate((True, False)):
            f, _ = skeleton(j, pose, np.zeros((len(lift), 3)), legacy=legacy)
            delta = apply(f['clavicle.L'], ac)-apply(f['scapula.L'], ac)
            gap = np.linalg.norm(delta, axis=1)*1000
            label = 'Original pivot' if legacy else 'Restored AC pivot'
            print(label, 'peak AC mismatch (mm)', gap.max())
            for col, angle in enumerate((30, 90, 150)):
                x, y = 360*col, 300*row
                centre = apply(f['clavicle.L'], ac)[angle]
                tile = render(draw, parts, f, angle, centre, (720, 510), 1980, True)
                board.paste(tile, (x, y+40))
                pen.text((x+12, y+10), f'{label}  /  {angle}°  /  {gap[angle]:.2f} mm',
                         font=font, fill='#eef5ff')
    pen.text((12, 616), 'Rear view    |    Left shoulder    |    AC landmark mismatch    |    Synthetic abduction',
             font=font, fill='#a3bbce')
    board.save(Path(__file__).with_name('shoulder.png'))


if __name__ == '__main__':
    main()
