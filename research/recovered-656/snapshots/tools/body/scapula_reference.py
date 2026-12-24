"""Compare rendered scapular excursion to independent frontal elevation curves."""
import argparse
from hashlib import sha256
from io import BytesIO
from pathlib import Path
import subprocess
from urllib.request import urlopen

import numpy as np
from scipy.spatial.transform import Rotation as R

if __package__:
    from . import core_shoulder
    from .full_body import bind, skeleton
else:
    import core_shoulder
    from full_body import bind, skeleton

BASE = ('https://raw.githubusercontent.com/Spartacus-shoulder-kinematics-dataset/'
        'shoulder-kinematics/ec0677cf0b8b7522dd64e44f6e20a0127e412544/spartacus/'
        'data/%236_Henninger_et_al/6a_PA/ST_medRotation_elevationFrontal_')
DIGEST = 'fba06faa56189c713aecf3e075c73c47c8944426d220c8b108e10158d27ec797'
GRID = np.arange(30,141,10)


def reference(cache):
    cache.mkdir(parents=True, exist_ok=True)
    files = []
    for i in range(1,21):
        path = cache/f'{i}.csv'
        if not path.exists():
            with urlopen(BASE+path.name, timeout=30) as response:
                path.write_bytes(response.read())
        files.append(path.read_bytes())
    if sha256(b''.join(files)).hexdigest() != DIGEST:
        raise ValueError('Henninger curve checksum mismatch')
    curves = []
    for blob in files:
        points = np.loadtxt(BytesIO(blob), delimiter=',')
        x, y = points[points[:,0].argsort()].T
        if x[0] > GRID[0] or x[-1] < GRID[-1]:
            continue
        # Medial rotation is negative during upward rotation. Remove
        # static landmark offsets, never extrapolate missing end ranges.
        sweep = -np.interp(GRID, x, y)
        curves.append(sweep-sweep[0])
    return np.array(curves)


def simulate(build):
    joints = bind(subprocess.check_output([build/'avatelier_motion','--bind-bones'], text=True))[0]
    degrees = np.linspace(10,155,291)
    pose = np.zeros((len(degrees),22,3))
    for k, sign in enumerate((1,-1)):
        pose[:,13+k,2] = sign*(.15*np.radians(degrees)-.45)
        pose[:,16+k,2] = sign*np.radians(degrees-90)-pose[:,13+k,2]
    out, diag = core_shoulder.solve(pose, 60, build)
    blades = np.radians(np.column_stack([diag[s+'_blade_deg'] for s in 'LR']))
    frames, _ = skeleton(joints, out, np.zeros((len(out),3)), blades)
    chest = R.from_matrix(frames['upper_chest'][:,:3,:3])
    blade = chest.inv()*R.from_matrix(frames['scapula.R'][:,:3,:3])
    # ISB anterior and superior correspond to display Z and Y.
    rotation = -blade.as_euler('YZX', degrees=True)[:,1]
    sweep = np.interp(GRID, degrees, rotation)
    speed = np.degrees((blade[41:261]*blade[40:260].inv()).magnitude())*60
    return sweep-sweep[0], speed.max()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache', type=Path, default=Path('build/henninger'))
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    args = parser.parse_args()
    curves = reference(args.cache)
    predicted, peak = simulate(args.build)
    print('elevation,mean_deg,sd_deg,render_deg')
    np.savetxt('/dev/stdout', np.column_stack((GRID, curves.mean(0), curves.std(0), predicted)),
               delimiter=',', fmt='%.3f')
    print('curves',len(curves),'individual RMS',np.sqrt(np.mean((curves-predicted)**2)),
          'mean curve RMS',np.sqrt(np.mean((curves.mean(0)-predicted)**2)), 'peak deg/s',peak)
