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


def projection(plane, curves, build, joints, *, surfaces=False):
    _, e, b, parts, frames = simulate_frames(build, plane)
    sc = joints['clavicle.R']
    ac = joints['shoulder.R'] + joints['crown'][1]/1.75*np.array([.011, .020, -.018])
    v = next(v for k, _, v, *_ in parts if k == 'scapula.R')
    ribs = np.vstack([q for k, _, q, *_ in parts
                      if k.startswith('rib') and k.endswith('.R')])
    if surfaces:
        from .scapula_clearance import surface, refine, interval_gaps, clearance
        blade_mesh = surface([(q-ac, f) for k, _, q, f, _ in parts if k == 'scapula.R'])
        chest_mesh = surface([(q, f) for k, _, q, f, _ in parts
                              if k.startswith('rib') and k.endswith('.R')])
    ribs = ribs[ConvexHull(ribs).vertices]
    v = v[ConvexHull(v).vertices]
    base = sample(e, b)
    path = geometry(e, frames['scapula.R'], ac, base)+base.apply(ac)
    for subject, curve in curves.items():
        measured = Rotation.from_rotvec(curve) * base[0]
        solved, centres, plane_gap = coupled(sc, ac, measured, path, v, ribs)
        if surfaces:
            refined, path_out, gaps = refine(blade_mesh, chest_mesh, sc, ac, measured,
                                             path, solved, centres)
            interior = interval_gaps(blade_mesh, chest_mesh, sc, ac, refined, path_out, 4)
            residual = np.degrees((refined * measured.inv()).magnitude())
        change = np.degrees((solved * measured.inv()).magnitude())
        shifts = np.linalg.norm(centres-path, axis=1)*1000
        for i, angle in enumerate(GRID):
            row = (plane, subject, angle, change[i], shifts[i], plane_gap[i]*1000)
            if surfaces:
                row += (clearance(blade_mesh, chest_mesh, measured[i], path[i]),
                        clearance(blade_mesh, chest_mesh, solved[i], centres[i]),
                        residual[i], np.linalg.norm(path_out[i]-path[i])*1000, gaps[i],
                        interior[i].min() if i < len(interior) else '')
            yield row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--cache', type=Path, default=Path('build/henninger-axis'))
    parser.add_argument('--surfaces', action='store_true',
                        help='refine using triangle distances (python-fcl 0.7.0.11)')
    args = parser.parse_args()
    joints, _, _ = bind(subprocess.check_output(
        [args.build/'avatelier_motion', '--bind-bones'], text=True))
    out = csv.writer(sys.stdout)
    header = 'plane subject angle adjustment_deg ac_shift_mm plane_gap_mm'.split()
    if args.surfaces:
        header += ('input_gap_mm solved_gap_mm refined_deg refined_ac_shift_mm '
                   'refined_gap_mm following_interval_min_mm').split()
    out.writerow(header)
    for plane in PLANES:
        data = records(args.cache, plane)
        out.writerows(projection(plane, training_curves(data), args.build, joints, surfaces=args.surfaces))


if __name__ == '__main__':
    main()
