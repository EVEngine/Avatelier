"""Right AC display-bone intersections in a common shoulder frame (manifold3d)."""
import argparse
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from .clavicle_reference import clavicle_frame, estimate, joint_rotations
from .full_body import bind
from .scapula_axis import calibration, fit_axis, geometry, trial
from .scapula_coupled import coupled
from .scapula_holdout import GRID, PLANES, sample
from .scapula_reference import simulate_frames
from .shoulder_socket import solid


def overlap(blade, collar, relative):
    from manifold3d import Error
    intersection = blade ^ collar.transform(np.column_stack((relative.as_matrix(), np.zeros(3))))
    if intersection.status() != Error.NoError:
        raise ValueError('AC mesh intersection failed')
    return intersection.volume()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--cache', type=Path, default=Path('build/henninger-axis'))
    parser.add_argument('--validation', type=Path, default=Path('build/ludewig'))
    args = parser.parse_args()
    joints, parts, _ = bind(subprocess.check_output(
        [args.build/'avatelier_motion', '--bind-bones'], text=True))
    gh = joints['shoulder.R']
    ac = gh + joints['crown'][1]/1.75*np.array([.011, .020, -.018])
    sc = joints['clavicle.R']
    v, f = next((v, f) for k, _, v, f, _ in parts if k == 'scapula.R')
    c, t = next((v, f) for k, _, v, f, _ in parts if k == 'clavicle.R')
    ribs = np.vstack([q for k, _, q, *_ in parts
                      if k.startswith('rib') and k.endswith('.R')])
    blade, collar = solid((v-ac)*1000, f), solid((c-ac)*1000, t)
    out = csv.writer(sys.stdout)
    out.writerow('plane mode input_deg overlap_mm3 gh_shift_from_fixed_mm'.split())
    out.writerow(['bind', 'bind', '', overlap(blade, collar, Rotation.identity()), ''])
    refs, _, _ = joint_rotations(args.validation)
    for p in PLANES:
        _, e, b, _, frames = simulate_frames(args.build, p)
        base = sample(e, b)
        original = sample(e, Rotation.from_matrix(frames['clavicle.R'][:, :3, :3]))
        path = geometry(e, frames['scapula.R'], ac, base)+base.apply(ac)
        mobile = estimate(sc, ac, path[0], refs, p)
        axis = trial(e, b, fit_axis(calibration(args.cache, p)))
        for angle, rel in zip(GRID, base.inv()*original):
            out.writerow([p, 'original', angle, overlap(blade, collar, rel), ''])
        for mode, positions in [('fixed', path), ('mobile', mobile)]:
            r, centres, _ = coupled(sc, ac, axis, positions, v, ribs)
            head = centres+r.apply(gh-ac)
            if mode == 'fixed':
                anchor = head
            # Hold twist convention identical for both paths. Measured axial
            # rotation is a separate sensitivity test, not a prediction.
            swing = clavicle_frame(centres-sc)*clavicle_frame(ac-sc).inv()
            axial = refs[p].as_euler('YZX')[:, 2]
            twist = Rotation.from_rotvec((axial-axial[0])[:, None]*(sc-ac)/np.linalg.norm(sc-ac))
            for label, orientation in [(mode, swing), (mode+'_twist', swing*twist)]:
                for i, rel in enumerate(r.inv()*orientation):
                    out.writerow([p, label, GRID[i], overlap(blade, collar, rel),
                                  np.linalg.norm(head[i]-anchor[i])*1000])


if __name__ == '__main__':
    main()
