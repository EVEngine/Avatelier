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


def transfer_axis(source, target, held):
    """Transfer a separate calibration sweep with one pooled, bounded gain.

    Fit the gain only on paired training shoulders. The target population
    mean uses all other complete target records, as in the generic control.
    """
    ids = sorted((source.keys() & target.keys()) - {held})
    if held not in source or len(ids) < 2:
        raise ValueError('Need a calibration record and at least two training pairs')
    x, y = [np.array([fit_axis(data[i][None]) for i in ids])
            for data in (source, target)]
    deviation = fit_axis(source[held][None]) - x.mean(axis=0)
    x -= x.mean(axis=0)
    y -= y.mean(axis=0)
    variance = np.sum(x*x)
    gain = np.clip(np.sum(x*y)/variance, 0., 1.) if variance > 1e-20 else 0.
    return fit_axis(other_subjects(target, held)) + gain*deviation


def audit(plane, data, build, joints, calibration=None, *, surfaces=False, sc_curves=None):
    curves = training_curves(data)
    _, e, blade, parts, frames = simulate_frames(build, plane)
    sc = joints['clavicle.R']
    ac = joints['shoulder.R'] + joints['crown'][1]/1.75*np.array([.011, .020, -.018])
    v = next(v for k, _, v, *_ in parts if k == 'scapula.R')
    ribs = np.vstack([q for k, _, q, *_ in parts
                      if k.startswith('rib') and k.endswith('.R')])
    if surfaces:
        from .scapula_clearance import surface, refine
        blade_mesh = surface([(q-ac, f) for k, _, q, f, _ in parts if k == 'scapula.R'])
        chest_mesh = surface([(q, f) for k, _, q, f, _ in parts
                              if k.startswith('rib') and k.endswith('.R')])
    ribs = ribs[ConvexHull(ribs).vertices]
    v = v[ConvexHull(v).vertices]
    base = sample(e, blade)
    path = geometry(e, frames['scapula.R'], ac, base)+base.apply(ac)
    if sc_curves is not None:
        from .clavicle_reference import estimate
        shifted = estimate(sc, ac, path[0], sc_curves, plane)
    for subject, (angles, channels) in data.items():
        training = other_subjects(curves, subject)
        axis = trial(e, blade, fit_axis(training))
        solved, centres, _ = coupled(sc, ac, axis, path, v, ribs)
        valid = (angles >= GRID[0]) & (angles <= GRID[-1])
        x = angles[valid]
        ref = Rotation.from_euler('YZX', channels[valid], degrees=True)
        modes = [('baseline', base), ('axis', axis), ('coupled', solved)]
        if surfaces:
            refined, _, _ = refine(blade_mesh, chest_mesh, sc, ac, axis, path, solved, centres)
            modes.append(('surface', refined))
        if sc_curves is not None:
            mobile, ends, _ = coupled(sc, ac, axis, shifted, v, ribs)
            modes.append(('mobile', mobile))
            if surfaces:
                adjusted, _, _ = refine(blade_mesh, chest_mesh, sc, ac, axis, shifted,
                                         mobile, ends)
                modes.append(('mobile_surface', adjusted))
        if calibration is not None and subject in calibration:
            slope = transfer_axis(calibration, curves, subject)
            personal = trial(e, blade, slope)
            constrained, _, _ = coupled(sc, ac, personal, path, v, ribs)
            modes.extend([('personal_axis', personal), ('personal_coupled', constrained)])
        for mode, knots in modes:
            pred = Slerp(GRID, knots)(x)
            angle, step = errors(ref, pred)
            for i, (value, change) in enumerate(zip(angle, step), 1):
                yield (plane, subject, mode, len(training), i, x[0], x[i], value, change)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--cache', type=Path, default=Path('build/henninger-axis'))
    parser.add_argument('--calibrate-on', choices=PLANES,
                        help='use one separate blade sweep to predict the other two planes')
    parser.add_argument('--surfaces', action='store_true',
                        help='compare generic triangle-distance refinement with plane contact')
    parser.add_argument('--clavicle-cache', type=Path,
                        help='also predict SC motion using other Ludewig planes')
    args = parser.parse_args()
    sc_curves = None
    if args.clavicle_cache:
        from .clavicle_reference import joint_rotations
        sc_curves = joint_rotations(args.clavicle_cache)[0]
    joints, _, _ = bind(subprocess.check_output(
        [args.build/'avatelier_motion', '--bind-bones'], text=True))
    out = csv.writer(sys.stdout)
    out.writerow('plane subject mode trained_on sample start_deg arm_deg error_deg step_error_deg'.split())
    source = (training_curves(records(args.cache, args.calibrate_on))
              if args.calibrate_on else None)
    for plane in PLANES:
        if plane != args.calibrate_on:
            out.writerows(audit(plane, records(args.cache, plane), args.build, joints, source,
                                 surfaces=args.surfaces, sc_curves=sc_curves))


if __name__ == '__main__':
    main()
