"""Diagnostic only. How much does collision avoidance change measured rotations?

The model supplies the AC trajectory and the absolute initial pose. Measured
motions are inputs here, so these residuals are not prediction accuracy.
"""
import argparse
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from .full_body import bind
from .scapula_axis import geometry, records, training_curves
from .scapula_coupled import coupled
from .scapula_holdout import GRID, PLANES, sample
from .scapula_reference import simulate_frames


def projection(plane, curves, build, joints):
    _, e, b, parts, frames = simulate_frames(build, plane)
    sc = joints['clavicle.R']
    ac = joints['shoulder.R'] + joints['crown'][1]/1.75*np.array([.011, .020, -.018])
    v = next(v for k, _, v, *_ in parts if k == 'scapula.R')
    ribs = np.vstack([q for k, _, q, *_ in parts
                      if k.startswith('rib') and k.endswith('.R')])
    ribs = ribs[ConvexHull(ribs).vertices]
    v = v[ConvexHull(v).vertices]
    base = sample(e, b)
    path = geometry(e, frames['scapula.R'], ac, base)+base.apply(ac)
    for subject, curve in curves.items():
        measured = Rotation.from_rotvec(curve) * base[0]
        solved, centres, clearance = coupled(sc, ac, measured, path, v, ribs)
        change = np.degrees((solved * measured.inv()).magnitude())
        shifts = np.linalg.norm(centres-path, axis=1)*1000
        for angle, turn, shift, gap in zip(GRID, change, shifts, clearance):
            yield plane, subject, angle, turn, shift, gap*1000


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--cache', type=Path, default=Path('build/henninger-axis'))
    args = parser.parse_args()
    joints, _, _ = bind(subprocess.check_output(
        [args.build/'avatelier_motion', '--bind-bones'], text=True))
    out = csv.writer(sys.stdout)
    out.writerow('plane subject angle adjustment_deg ac_shift_mm plane_gap_mm'.split())
    for plane in PLANES:
        data = records(args.cache, plane)
        out.writerows(projection(plane, training_curves(data), args.build, joints))


if __name__ == '__main__':
    main()
