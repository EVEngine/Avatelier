"""Bilateral AC surface distances on saved replay poses (python-fcl 0.7.0.11)."""
import argparse
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from .full_body import bind, skeleton
from .scapula_clearance import surface, clearance


def distances(parts, frames):
    meshes = {k: (v, f) for k, _, v, f, _ in parts}
    for side in ('.L', '.R'):
        collar = surface([meshes['clavicle'+side]])
        blade = surface([meshes['scapula'+side]])
        for i, (c, b) in enumerate(zip(frames['clavicle'+side], frames['scapula'+side])):
            rotation = Rotation.from_matrix(b[:3, :3].T @ c[:3, :3])
            translation = b[:3, :3].T @ (c[:3, 3] - b[:3, 3])
            yield side, i, clearance(collar, blade, rotation, translation)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--glide', action='store_true', help='offline SC lift on consecutive frames')
    parser.add_argument('clips', nargs='+', type=Path)
    parser.add_argument('--share', action='store_true', help='allow GH-centred scapular rotation with --glide')
    args = parser.parse_args()
    if args.share and not args.glide:
        parser.error('--share requires --glide')
    joints, parts, _ = bind(subprocess.check_output(
        [args.build/'avatelier_motion', '--bind-bones'], text=True))
    out = csv.writer(sys.stdout)
    out.writerow(['clip', 'side', 'frame', 'surface_gap_mm'] + (['glide_mm'] if args.glide else []))
    for clip in args.clips:
        with np.load(clip) as motion:
            frames, _ = skeleton(joints, motion['local_rad'], motion['root_m'], motion['blades'])
        if args.glide:
            from .acromial_glide import glide
            frames, offsets = glide(joints, parts, frames, weight=2., share=args.share)
        for side, i, gap in distances(parts, frames):
            out.writerow([clip.stem, side, i, gap] + ([offsets[side][i]] if args.glide else []))


if __name__ == '__main__':
    main()
