"""Measure pairwise axillary mesh intersections in mm³ on solved motion clips.

Requires manifold3d (tested with 4.0.0) for this offline audit only. Overlap
between three muscles can contribute to several pairs. Never interpret their
sum as a union volume. Clip arrays use the full_body skeleton convention.
"""
import argparse
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np

if __package__:
    from . import full_body, tissue_view
else:
    import full_body
    import tissue_view


def intersections(meshes, side):
    """Return pairwise volumes for one side of a snapshot in metres."""
    from manifold3d import Error, Manifold, Mesh64

    solids = {}

    def solid(key):
        if key not in solids:
            vertices, triangles = meshes[key]
            if tissue_view._volume6(vertices, triangles) < 0:
                triangles = triangles[:, ::-1]
            mesh = Mesh64(np.ascontiguousarray(vertices*1000, dtype=np.float64),
                          np.ascontiguousarray(triangles, dtype=np.uint64))
            obj = Manifold(mesh)
            if obj.status() != Error.NoError or not obj.volume() > 0:
                raise ValueError(f'Invalid closed surface {key}: {obj.status()}')
            solids[key] = obj
        return solids[key]

    result = {}
    for source, targets in (
        ('coracobrachialis', ('pectoralis_', 'latissimus_', 'deltoid_', 'biceps_')),
        ('deltoid_anterior', ('pectoralis_', 'deltoid_lateral', 'biceps_')),
    ):
        a = solid(source+side)
        for prefix in targets:
            keys = [k for k in meshes if k.startswith(prefix) and k.endswith(side)]
            if not keys:
                raise KeyError(prefix+side)
            total = 0.
            for key in keys:
                overlap = a ^ solid(key)
                volume = overlap.volume()
                if overlap.status() != Error.NoError or not np.isfinite(volume) or volume < -1e-4:
                    raise ValueError(f'Invalid intersection of {source+side} and {key}')
                total += max(volume, 0.)
            result[f'{source}_{prefix.rstrip("_")}_mm3'] = total
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('clip', type=Path)
    parser.add_argument('frames', nargs='+', type=int)
    parser.add_argument('--exe', type=Path, default=Path('build/core/avatelier_motion'))
    parser.add_argument('--activation', type=float, default=0., help='Uniform muscle activation [0,1]')
    parser.add_argument('--coupled', action='store_true',
                        help='Compare replay with experimental deltoid contact and report adjacent tissues')
    parser.add_argument('--window', action='store_true',
                        help='Compare replay and bidirectional temporal contact on consecutive frames')
    parser.add_argument('--joint-window', action='store_true',
                        help='Also move cuff and triceps lofts and measure contact with display bones')
    parser.add_argument('--elastic', action='store_true',
                        help='Add a continuous 24-step fascia solve with longitudinal stretch penalties')
    parser.add_argument('--sections', action='store_true',
                        help='Compare direct section deformation with two six-step refinements of the elastic result')
    args = parser.parse_args()
    if args.sections:
        args.elastic = True
    if args.elastic:
        args.fascia = True
    if args.joint_window:
        args.window = True
    if args.window:
        if len(args.frames) < 3 or np.any(np.diff(args.frames) != 1):
            parser.error('--window needs at least three consecutive ascending frame indices')
        args.coupled = True
    if args.coupled:
        args.deltoid = True
    if not 0. <= args.activation <= 1.:
        parser.error('activation must be in [0,1]')
    joints, parts, _ = full_body.bind(subprocess.check_output([args.exe, '--bind-bones'], text=True))
    volumes = tissue_view.bind_volumes(args.exe)
    with np.load(args.clip) as data:
        if min(args.frames) < 0 or max(args.frames) >= len(data['local_rad']):
            parser.error('frame index out of range')
        frames, _ = full_body.skeleton(joints, data['local_rad'], data['root_m'], data['blades'])
    def capture(index):
        items = tissue_view.snapshot(args.exe, frames, index, dict.fromkeys(volumes, args.activation), volumes)
        meshes = {k: (v, f) for k, v, f, _ in items}
        for side in ('.R', '.L'):
            row = dict(frame=index, side=side, activation=args.activation, **intersections(meshes, side))
            if writer is None:
                writer = csv.DictWriter(sys.stdout, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)


if __name__ == '__main__':
    main()
