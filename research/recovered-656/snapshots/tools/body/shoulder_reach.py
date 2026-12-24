"""Offline right straight-arm target sweep. Targets come from baseline FK."""
import argparse
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from .full_body import bind
from .scapula_axis import calibration, fit_axis, geometry, trial
from .scapula_coupled import coupled
from .scapula_holdout import GRID, excursion, load_curves, sample
from .scapula_reference import simulate_frames
from .shoulder_socket import solid, bone_gap


def aim(arm, direction, desired):
    """Smallest swing in world space, retaining twist for nearby targets."""
    a = direction / np.linalg.norm(direction, axis=1, keepdims=True)
    b = desired / np.linalg.norm(desired, axis=1, keepdims=True)
    dot = np.sum(a*b, axis=1)
    if not np.isfinite(dot).all() or np.any(dot < -1+1e-10):
        raise ValueError('Expected nonzero, non-antipodal target directions')
    swing = Rotation.from_quat(np.column_stack((np.cross(a, b), 1+dot)))
    return swing * arm, np.degrees(swing.magnitude())


def sweep(joints, parts, plane, args, reference):
    gh, elbow, wrist = (joints[k+'.R'] for k in ('shoulder', 'elbow', 'wrist'))
    sc = joints['clavicle.R']
    ac = gh + joints['crown'][1]/1.75*np.array([.011, .020, -.018])
    meshes = {k: (v, f) for k, _, v, f, _ in parts}
    v, f = meshes['scapula.R']
    h, hf = meshes['humerus.R']
    blade_mesh = solid((v-gh)*1000, f)
    arm_mesh = solid((h-gh)*1000, hf)
    ribs = np.vstack([q for k, (q, _) in meshes.items()
                      if k.startswith('rib') and k.endswith('.R')])
    _, e, b, _, frames = simulate_frames(args.build, plane)
    target = trial(e, b, fit_axis(calibration(args.cache, plane)))
    path = geometry(e, frames['scapula.R'], ac, target) + target.apply(ac)
    start = path + sample(e, b).apply(gh-ac)
    arm, fore = [sample(e, Rotation.from_matrix(frames[k+'.R'][:, :3, :3]))
                 for k in ('shoulder', 'elbow')]
    direction = arm.apply(elbow-gh) + fore.apply(wrist-elbow)
    length = np.linalg.norm(elbow-gh)+np.linalg.norm(wrist-elbow)
    if not np.allclose(np.linalg.norm(direction, axis=1), length, rtol=0, atol=1e-8):
        raise ValueError('Expected a straight-arm sweep')
    wrists = start+direction
    for mode, reach in [('free', None), ('target', (gh, wrists, length))]:
        rot, centres, clearance = coupled(sc, ac, target, path, v, ribs, reach=reach)
        shoulder = centres+rot.apply(gh-ac)
        aimed, swing = aim(arm, direction, wrists-shoulder)
        turned = aimed * arm.inv() * fore
        hand = shoulder + aimed.apply(elbow-gh) + turned.apply(wrist-elbow)
        error = np.degrees((excursion(rot)*excursion(reference).inv()).magnitude())
        for i, rel in enumerate(rot.inv()*aimed):
            mesh = arm_mesh.transform(np.column_stack((rel.as_matrix(), np.zeros(3))))
            yield (plane, mode, GRID[i], error[i], swing[i], clearance[i]*1000,
                   np.linalg.norm(centres[i]-path[i])*1000,
                   np.linalg.norm(shoulder[i]+direction[i]-wrists[i])*1000,
                   np.linalg.norm(hand[i]-wrists[i])*1000,
                   bone_gap(blade_mesh, mesh))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--cache', type=Path, default=Path('build/henninger-axis'))
    parser.add_argument('--validation', type=Path, default=Path('build/ludewig'))
    args = parser.parse_args()
    joints, parts, _ = bind(subprocess.check_output(
        [args.build/'avatelier_motion', '--bind-bones'], text=True))
    writer = csv.writer(sys.stdout)
    writer.writerow('plane mode input_deg scapula_error_deg arm_swing_deg rib_bound_mm '
                    'ac_shift_mm before_aim_mm wrist_error_mm bone_gap_mm'.split())
    for plane, ref in load_curves(args.validation).items():
        writer.writerows(sweep(joints, parts, plane, args, ref))


if __name__ == '__main__':
    main()
