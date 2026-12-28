"""Ludewig #11 paired SC, AC and ST group means. Offline right shoulder only."""
import argparse
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from .full_body import bind
from .scapula_axis import geometry
from .scapula_clearance import clearance, surface
from .scapula_holdout import GRID, PLANES, excursion, joint_curves, load_curves, sample
from .scapula_reference import simulate_frames


def joint_rotations(cache):
    sc = ('protraction', 'elevation', 'rotation')
    ac = ('protraction', 'medRotation', 'antRotation')
    def read(joint, fields, checksum):
        raw = joint_curves(cache, joint, fields, checksum)
        return {p: Rotation.from_euler('YZX', np.column_stack(
            [raw[p, c] for c in fields])*[1, 1, -1], degrees=True) for p in PLANES}

    return (read('SC', sc, 'ca0cae2b7e9b629e3a1dd59d7840c226ca21d30e48182a714c7e854c45e7dde2'),
            read('AC', ac, '6e805780f6d20ff1d481ea42da534de812641493f706dc7f3f3db7232faada0e'),
            load_curves(cache))


def clavicle_frame(vector):
    """Map display -X onto SC to AC, with zero twist."""
    x, y, z = np.moveaxis(vector, -1, 0)
    return Rotation.from_euler('YZX', np.stack((
        np.arctan2(z, -x), -np.arctan2(y, np.hypot(x, z)), np.zeros_like(x)), axis=-1))


def paths(sc, ac, baseline, reference):
    shaft = baseline-sc
    length = np.linalg.norm(ac-sc)
    model = sc + shaft*length/np.linalg.norm(shaft, axis=1)[:, None]
    # Apply differences of the two directional angles. Axial rotation does
    # not move the endpoint. Preserve the baseline initial shaft direction.
    angles = reference.as_euler('YZX')
    angles[:, :2] += clavicle_frame(shaft[0]).as_euler('YZX')[:2]-angles[0, :2]
    anchored = Rotation.from_euler('YZX', angles)
    axis = np.array([-length, 0., 0.])
    return {'model': model, 'anchored': sc+anchored.apply(axis),
            'absolute': sc+reference.apply(axis)}


def estimate(sc, ac, start, rotations, held):
    """Fit constant angular rates to the other two plane means only."""
    training = [r.as_euler('YZX') for plane, r in rotations.items() if plane != held]
    mean = np.mean(training, axis=0)
    elevation = GRID-GRID[0]
    slope = elevation @ (mean-mean[0]) / (elevation @ elevation)
    angles = clavicle_frame(start-sc).as_euler('YZX') + elevation[:, None]*slope
    frame = Rotation.from_euler('YZX', angles)
    return sc+frame.apply([-np.linalg.norm(ac-sc), 0., 0.])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--cache', type=Path, default=Path('build/ludewig'))
    args = parser.parse_args()
    joints, parts, _ = bind(subprocess.check_output(
        [args.build/'avatelier_motion', '--bind-bones'], text=True))
    sc = joints['clavicle.R']
    ac = joints['shoulder.R'] + joints['crown'][1]/1.75*np.array([.011, .020, -.018])
    scapula = surface([(v-ac, t) for k, _, v, t, _ in parts if k == 'scapula.R'])
    chest = surface([(v, t) for k, _, v, t, _ in parts if k.startswith('rib') and k.endswith('.R')])
    s, a, b = joint_rotations(args.cache)
    out = csv.writer(sys.stdout)
    out.writerow('plane mode elevation_deg closure_deg x_mm y_mm z_mm ac_shift_mm rib_gap_mm'.split())
    for p in PLANES:
        _, e, rot, _, frames = simulate_frames(args.build, p)
        start = sample(e, rot)[0]
        blade = excursion(b[p])*start
        closure = np.degrees((excursion(s[p]*a[p])*excursion(b[p]).inv()).magnitude())
        base = geometry(e, frames['scapula.R'], ac, blade)+blade.apply(ac)
        trajectories = paths(sc, ac, base, s[p])
        trajectories['estimated'] = estimate(sc, ac, base[0], s, p)
        for mode, path in trajectories.items():
            for i, pos in enumerate(path):
                out.writerow([p, mode, GRID[i], closure[i], *((pos-sc)*1000),
                              np.linalg.norm(pos-trajectories['model'][i])*1000,
                              clearance(scapula, chest, blade[i], pos)])


if __name__ == '__main__':
    main()
