"""Right shoulder display-mesh audit. Requires manifold3d 4.0.0.

Medial rays sample the socket region, not labelled cartilage. The global
minimum gap also includes the acromion and the coracoid.
"""
import argparse
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from .full_body import apply, bind
from .scapula_axis import calibration, fit_axis, geometry, trial
from .scapula_coupled import coupled, transport_arm
from .scapula_holdout import GRID, PLANES, sample
from .scapula_reference import simulate_frames


def solid(vertices, faces):
    from manifold3d import Error, Manifold, Mesh64
    mesh = Manifold(Mesh64(np.ascontiguousarray(vertices, dtype=float),
                           np.ascontiguousarray(faces, dtype=np.uint64)))
    if mesh.status() != Error.NoError or not mesh.volume() > 0:
        raise ValueError('Expected closed outward-facing display bone')
    return mesh


def socket_gaps(blade, arm):
    gaps = []
    for y in (-.2, 0., .2):
        for z in (-.4, -.2, 0.):
            end = np.array([1., y, z])*60
            cup = blade.ray_cast(np.zeros(3), end)
            head = arm.ray_cast(np.zeros(3), end)
            if cup and head:
                gaps.append(np.linalg.norm(cup[0].position)-np.linalg.norm(head[0].position))
    return np.asarray(gaps)


def poses(e, original, shoulder, blade, target, path, ac, gh):
    arm = sample(e, Rotation.from_matrix(shoulder[:, :3, :3]))
    before = sample(e, original)
    old = geometry(e, blade, ac, before) + before.apply(gh)
    new = path + target.apply(gh-ac)
    # Holding the old arm position isolates errors from updating only the blade.
    for mode, rot, socket, centre in [('baseline', before, old, old),
                                      ('blade_only', target, new, old),
                                      ('chain', target, new, new)]:
        yield mode, rot.inv()*arm, rot.inv().apply(centre-socket)*1000, (centre-old)*1000


def main():
    from manifold3d import Error
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--cache', type=Path, default=Path('build/henninger-axis'))
    parser.add_argument('--arm', action='store_true',
                        help='report chain continuity on nearest source frames instead')
    args = parser.parse_args()
    joints, parts, _ = bind(subprocess.check_output(
        [args.build/'avatelier_motion', '--bind-bones'], text=True))
    gh = joints['shoulder.R']
    ac = gh + joints['crown'][1]/1.75*np.array([.011, .020, -.018])
    meshes = {key: (v, f) for key, _, v, f, _ in parts}
    ribs = np.vstack([v for k, (v, _) in meshes.items()
                      if k.startswith('rib') and k.endswith('.R')])
    v, f = meshes['scapula.R']
    h, hf = meshes['humerus.R']
    scapula = solid((v-gh)*1000, f)
    humerus = solid((h-gh)*1000, hf)
    writer = csv.writer(sys.stdout)
    if args.arm:
        writer.writerow('plane angle pivot_mm wrist_shift_mm elbow_gap_mm wrist_gap_mm'.split())
    else:
        writer.writerow('plane mode elevation_deg pivot_error_mm arm_shift_mm overlap_mm3 '
                    'bone_gap_mm rays median_ray_gap_mm'.split())
    for plane in PLANES:
        _, e, b, _, frames = simulate_frames(args.build, plane)
        target = trial(e, b, fit_axis(calibration(args.cache, plane)))
        blade = frames['scapula.R']
        path = geometry(e, blade, ac, target) + target.apply(ac)
        rot, centres, _ = coupled(joints['clavicle.R'], ac, target, path, v, ribs)
        if args.arm:
            idx = np.abs(GRID[:, None]-e).argmin(1)
            base = {k: value[idx] for k, value in frames.items()}
            new = transport_arm(base, 'R', gh, rot, centres-rot.apply(ac))

            def gap(parent, child):
                point = joints[child]
                delta = apply(new[parent], point) - apply(new[child], point)
                return np.linalg.norm(delta, axis=1)*1000

            wrist = joints['wrist.R']
            shift = apply(new['wrist.R'], wrist)-apply(base['wrist.R'], wrist)
            for row in zip(e[idx], gap('scapula.R', 'shoulder.R'),
                           np.linalg.norm(shift, axis=1)*1000, gap('shoulder.R', 'elbow.R'),
                           gap('elbow.R', 'wrist.R')):
                writer.writerow([plane, *row])
            continue
        for name, relative, offsets, shifts in poses(
                e, b, frames['shoulder.R'], blade, rot, centres, ac, gh):
            for angle, r, t, delta in zip(GRID, relative, offsets, shifts):
                arm = humerus.transform(np.column_stack((r.as_matrix(), t)))
                intersection = scapula ^ arm
                if intersection.status() != Error.NoError:
                    raise ValueError('Shoulder intersection failed')
                gaps = socket_gaps(scapula, arm)
                writer.writerow([plane, name, angle, np.linalg.norm(t), np.linalg.norm(delta),
                                 intersection.volume(), scapula.min_gap(arm, 60.), len(gaps),
                                 np.median(gaps) if len(gaps) else ''])


if __name__ == '__main__':
    main()
