"""Offline right scapula axis experiment. No runtime pose changes."""
import argparse
from hashlib import sha256
from io import BytesIO
from pathlib import Path
from urllib.request import urlopen

import numpy as np
from scipy.spatial.transform import Rotation as R

from .scapula_reference import BASE, simulate_frames
from .scapula_holdout import GRID, PLANES, excursion, load_curves, sample

CHECKS = dict(zip(PLANES, (
    '924ae5b2cf4fbbf3ccf4a29a9757922f4daff6118b7402633e18bd106a6aaab0',
    '647292d1648303ec895c40e192a08eb6205366d6a44c528cfad8381738830cba',
    'a539034c9bf1df09d9af3b05b5a16571f4dba11a968d96abbe3f88c009e13b1d')))


def records(cache, plane):
    """Henninger 6a_PA. Keep subjects paired across all three axes."""
    digest = sha256()
    channels = []
    for component in ('protraction', 'medRotation', 'tilt'):
        folder = cache / plane / component
        folder.mkdir(parents=True, exist_ok=True)
        values = []
        for i in range(1, 21):
            path = folder / f'{i}.csv'
            if not path.exists():
                with urlopen(BASE.format(plane=plane, component=component)+path.name,
                             timeout=30) as response:
                    path.write_bytes(response.read())
            blob = path.read_bytes()
            digest.update(blob)
            x, y = np.loadtxt(BytesIO(blob), delimiter=',').T
            values.append((x, y))
        channels.append(values)
    if digest.hexdigest() != CHECKS[plane]:
        raise ValueError('Henninger data checksum mismatch')
    result = {}
    for subject, rows in enumerate(zip(*channels), 1):
        x = rows[0][0]
        if not all(np.array_equal(x, row[0]) for row in rows):
            raise ValueError('Unpaired rotation components')
        result[subject] = x, np.column_stack([row[1] for row in rows])*[1, 1, -1]
    return result


def training_curves(data):
    curves = {}
    for subject, (x, angles) in data.items():
        if x.min() > GRID[0] or x.max() < GRID[-1]:
            continue
        order = x.argsort()
        c = np.column_stack([np.interp(GRID, x[order], y[order]) for y in angles.T])
        curves[subject] = excursion(R.from_euler('YZX', c, degrees=True)).as_rotvec()
    return curves


def calibration(cache, plane):
    return np.array(list(training_curves(records(cache, plane)).values()))


def fit_axis(curves):
    # Least squares through the origin, radians per degree of elevation.
    arm = GRID - GRID[0]
    return arm @ curves.mean(axis=0) / (arm @ arm)


def trial(elevation, blade, slope):
    start = sample(elevation, blade)[0]
    return R.from_rotvec((GRID - GRID[0])[:, None] * slope) * start


def geometry(elevation, matrices, ac, rotation):
    # Rigid chest in the controlled sweep. Preserve the original AC trajectory.
    path = matrices[:, :3, :3] @ ac + matrices[:, :3, 3]
    centres = np.column_stack([np.interp(GRID, elevation, x) for x in path.T])
    return centres - rotation.apply(ac)


def main():
    import subprocess
    from scipy.spatial import cKDTree
    from .full_body import bind
    from .mesh_crossings import crossing_count

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--cache', type=Path, default=Path('build/henninger-axis'))
    parser.add_argument('--validation', type=Path, default=Path('build/ludewig'))
    args = parser.parse_args()
    joints, _, _ = bind(subprocess.check_output(
        [args.build/'avatelier_motion', '--bind-bones'], text=True))
    ac = joints['shoulder.R'] + joints['crown'][1]/1.75*np.array([.011, .020, -.018])
    print('plane,mode,angle,error_deg,rib_crossing_pairs,inferior_nearest_vertex_mm')
    for plane, ref in load_curves(args.validation).items():
        slope = fit_axis(calibration(args.cache, plane))
        _, e, blade, parts, frames = simulate_frames(args.build, plane)
        ribs = np.vstack([v[f] for k, _, v, f, _ in parts if k.startswith('rib')])
        tree = cKDTree(ribs.reshape(-1, 3))
        v, f = next((v, f) for k, _, v, f, _ in parts if k == 'scapula.R')
        tip = v[:, 1].argmin()
        for name, rot in [('baseline', sample(e, blade)), ('axis', trial(e, blade, slope))]:
            error = np.degrees((excursion(rot) * excursion(ref).inv()).magnitude())
            offsets = geometry(e, frames['scapula.R'], ac, rot)
            for angle, r, t, err in zip(GRID, rot, offsets, error):
                points = r.apply(v) + t
                print(plane, name, angle, err, crossing_count(points[f], ribs),
                      tree.query(points[tip])[0]*1000, sep=',')


if __name__ == '__main__':
    main()
