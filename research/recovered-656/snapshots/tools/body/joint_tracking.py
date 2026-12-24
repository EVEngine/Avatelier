"""Compare three right-joint controllers on every sample of the same AMASS clip."""
import argparse
from pathlib import Path
import subprocess
import sys

import numpy as np
from shoulder_replay import reference, replay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--npz', required=True, type=Path)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    time, ref = reference(args.npz)
    errors = {}
    for mode in ('baseline', 'active'):
        data, header = replay(args.build/'avatelier_shoulder_system', time, ref,
                              spatial=True, active=mode == 'active')
        errors['shoulder_'+mode] = abs(data[:, header.split(',').index('arm_deg')]-np.degrees(ref[:, 0]))
    for joint, exe in [('elbow', 'elbow_system'), ('hip', 'hip_tracking')]:
        path = args.output/(joint+'.csv')
        subprocess.run([sys.executable, Path(__file__).with_name(joint+'_replay.py'),
                        '--exe', args.build/('avatelier_'+exe), '--npz', args.npz, '--output', path],
                       check=True)
        rows = np.genfromtxt(path, names=True, delimiter=',')
        if len(rows) != len(time) or not np.allclose(rows['time_s'], time, atol=1e-6):
            raise ValueError(joint+' timestamp mismatch')
        if joint == 'hip':
            for mode in ('baseline', 'active'):
                errors['hip_'+mode] = rows[mode+'_error_deg']
        else:
            errors['elbow_baseline'] = abs(rows['baseline_deg']-rows['target_deg'])
            errors['elbow_active'] = abs(rows['controlled_deg']-rows['target_deg'])
    values = np.column_stack([time, *errors.values()])
    if not np.isfinite(values).all():
        raise ValueError('non-finite tracking results')
    np.savetxt(args.output/'errors.csv', values, delimiter=',', comments='', fmt='%.9g',
               header='time_s,'+','.join(name+'_deg' for name in errors))
    print('joint/mode            RMS     P95    peak (degrees)')
    for name, e in errors.items():
        print(f'{name:20} {np.sqrt(np.mean(e**2)):6.3f} {np.percentile(e,95):7.3f} {e.max():7.3f}')


if __name__ == '__main__':
    main()
