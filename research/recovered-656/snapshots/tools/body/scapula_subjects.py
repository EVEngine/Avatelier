"""Cross-validate right blade excursions on recorded Henninger raising samples.

Each trial supplies only its plane and elevation sequence. No time stamps are
available. The reference and every model are zeroed at the first common sample.
"""
import argparse
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation, Slerp

from .full_body import bind
from .scapula_axis import fit_axis, geometry, records, training_curves, trial
from .scapula_coupled import coupled
from .scapula_holdout import GRID, PLANES, excursion, sample
from .scapula_reference import simulate_frames


def other_subjects(curves, held):
    return np.stack([v for k, v in curves.items() if k != held])


def errors(reference, prediction):
    angles = (excursion(prediction)*excursion(reference).inv()).magnitude()

    def steps(r):
        return r[1:]*r[:-1].inv()

    increments = (steps(prediction)*steps(reference).inv()).magnitude()
    return np.degrees(angles[1:]), np.degrees(increments)


def audit(plane, data, build, joints):
    curves = training_curves(data)
    _, e, blade, parts, frames = simulate_frames(build, plane)
    sc = joints['clavicle.R']
    ac = joints['shoulder.R'] + joints['crown'][1]/1.75*np.array([.011, .020, -.018])
    v = next(v for k, _, v, *_ in parts if k == 'scapula.R')
    ribs = np.vstack([q for k, _, q, *_ in parts
                      if k.startswith('rib') and k.endswith('.R')])
    ribs = ribs[ConvexHull(ribs).vertices]
    v = v[ConvexHull(v).vertices]
    base = sample(e, blade)
    path = geometry(e, frames['scapula.R'], ac, base)+base.apply(ac)
    for subject, (angles, channels) in data.items():
        training = other_subjects(curves, subject)
        axis = trial(e, blade, fit_axis(training))
        solved, _, _ = coupled(sc, ac, axis, path, v, ribs)
        valid = (angles >= GRID[0]) & (angles <= GRID[-1])
        x = angles[valid]
        ref = Rotation.from_euler('YZX', channels[valid], degrees=True)
        for mode, knots in [('baseline', base), ('axis', axis), ('coupled', solved)]:
            pred = Slerp(GRID, knots)(x)
            angle, step = errors(ref, pred)
            for i, (value, change) in enumerate(zip(angle, step), 1):
                yield (plane, subject, mode, len(training), i, x[0], x[i], value, change)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--cache', type=Path, default=Path('build/henninger-axis'))
    args = parser.parse_args()
    joints, _, _ = bind(subprocess.check_output(
        [args.build/'avatelier_motion', '--bind-bones'], text=True))
    out = csv.writer(sys.stdout)
    out.writerow('plane subject mode trained_on sample start_deg arm_deg error_deg step_error_deg'.split())
    for plane in PLANES:
        out.writerows(audit(plane, records(args.cache, plane), args.build, joints))


if __name__ == '__main__':
    main()
