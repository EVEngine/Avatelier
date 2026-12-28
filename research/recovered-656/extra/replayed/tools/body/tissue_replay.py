"""Render no-skin snapshots from a full_body.py --tissue output directory."""
import argparse
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont

if __package__:
    from .full_body import bind, skeleton
    from .full_glb import export
    from .full_visual import render
    from .tissue_view import snapshot
else:
    from full_body import bind, skeleton
    from full_glb import export
    from full_visual import render
    from tissue_view import snapshot


class Playback:
    def __init__(self, folder, exe):
        self.exe = exe
        joints, self.bones, self.credits = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        with np.load(folder/'motion.npz') as data:
            self.frames, self.xyz = skeleton(joints, data['local_rad'], data['root_m'], data['blades'])
            self.fps = float(data['fps'])
        with np.load(folder/'fibres.npz') as data:
            self.names = data['names']
            self.activation = data['activation']
            self.slide = data.get('lateral_slide_m')

    def meshes(self, i):
        activation = dict(zip(self.names, self.activation[i]))
        for name, key, vertices, faces, _ in self.bones:
            m = self.frames[key][i]
            yield name, vertices@m[:3,:3].T + m[:3,3], faces, (183,197,208)
        yield from snapshot(self.exe, self.frames, i, activation)

    def write(self, folder, i):
        parts = [(name, 'world', v, t, c) for name,v,t,c in self.meshes(i)]
        export(folder/f'tissue-{i}.glb', parts, {'world':np.eye(4)[None]}, self.fps, self.credits)
        vertices, faces, colors, offset = [], [], [], 0
        for _, _, v,t,c in parts:
            vertices.append(v)
            faces.append(t+offset)
            colors.append(np.tile(c, (len(t),1)))
            offset += len(v)
        # Render just the orthographic panels. There is no independent
        # muscle reference surface, so omit the skeleton error overlay.
        render(folder/f'tissue-{i}.png', np.vstack(vertices)[None], np.vstack(faces),
               np.vstack(colors), self.xyz[i:i+1,:22], self.xyz[i:i+1,:22], frames=[i], mesh_only=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--exe', type=Path, default=Path('build/core/avatelier_motion'))
    parser.add_argument('--frames', nargs='+', type=int)
    args = parser.parse_args()
    clip = Playback(args.folder, args.exe)
    for index in args.frames or [len(clip.xyz)//2]:
        clip.write(args.folder, index)
