"""Compare rendered scapular excursion to frontal and sagittal elevation curves."""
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
        'data/%236_Henninger_et_al/6a_PA/ST_{component}_elevation{plane}_')
DIGEST = {'Sagittal': '6b34443368a4efb8873afa3e6b40940882dc8072629b5df30bec18239f7d6789',
          'Frontal': 'fba06faa56189c713aecf3e075c73c47c8944426d220c8b108e10158d27ec797'}
EXTRA = {'protraction':'aef2dcc9ba9ea420158924fb9bcaf4782aa4f48170814d0e67536f53d93c1c6d',
         'tilt':'bdf752c07b4f1a8d10f06a7feb4f53eed59e5f5206c51c875f6cbcc012932efa'}
GRID = np.arange(30,141,10)


def reference(cache, plane, component="medRotation"):
    cache.mkdir(parents=True, exist_ok=True)
    files = []
    for i in range(1,21):
        path = cache/f'{i}.csv'
        if not path.exists():
            with urlopen(BASE.format(plane=plane, component=component)+path.name, timeout=30) as response:
                path.write_bytes(response.read())
        files.append(path.read_bytes())
    if sha256(b''.join(files)).hexdigest() != EXTRA.get(component, DIGEST[plane]):
        raise ValueError('Henninger curve checksum mismatch')
    curves = []
    for blob in files:
        points = np.loadtxt(BytesIO(blob), delimiter=',')
        x, y = points[points[:,0].argsort()].T
        if x[0] > GRID[0] or x[-1] < GRID[-1]:
            continue
        # Medial rotation is negative during upward rotation. Remove
        # static landmark offsets, never extrapolate missing end ranges.
        sweep = np.interp(GRID, x, y) * (-1 if component == 'medRotation' else 1)
        curves.append(sweep-sweep[0])
    return np.array(curves)


def rib_clearance(parts, frames, indices):
    """Vertex distances in mm for the rigid-chest sweep, not signed contact."""
    from scipy.spatial import cKDTree
    ribs = np.vstack([v for name, _, v, *_ in parts if name.startswith('rib')])
    tree = cKDTree(ribs)
    scapula = next(v for name, _, v, *_ in parts if name == 'scapula.R')
    inferior = scapula[:,1].argmin()
    distances = []
    for index in indices:
        m = frames['scapula.R'][index]
        points = scapula @ m[:3,:3].T + m[:3,3]
        distance = tree.query(points)[0]
        distances.append((distance.min(), distance[inferior]))
    return np.array(distances)*1000


def simulate(build, plane, *, measure_ribs=False, component="medRotation"):
    joints, parts, _ = bind(subprocess.check_output([build/'avatelier_motion','--bind-bones'], text=True))
    degrees = np.linspace(10,155,291)
    pose = np.zeros((len(degrees),22,3))
    for k, sign in enumerate((1,-1)):
        pose[:,13+k,2] = sign*(.15*np.radians(degrees)-.45)
        pose[:,16+k,2] = sign*np.radians(degrees-90)-pose[:,13+k,2]
        if plane == 'Sagittal':
            collar = R.from_rotvec(pose[:,13+k])
            turn = R.from_euler('y', -sign*np.pi/2)
            pose[:,16+k] = (collar.inv()*turn*collar*R.from_rotvec(pose[:,16+k])).as_rotvec()
    out, diag = core_shoulder.solve(pose, 60, build)
    blades = np.radians(np.column_stack([diag[s+'_blade_deg'] for s in 'LR']))
    frames, _ = skeleton(joints, out, np.zeros((len(out),3)), blades)
    chest = R.from_matrix(frames['upper_chest'][:,:3,:3])
    blade = chest.inv()*R.from_matrix(frames['scapula.R'][:,:3,:3])
    # ISB anterior and superior correspond to display Z and Y.
    # ISB right axis corresponds to negative display X.
    yaw, medial, tilt = blade.as_euler('YZX', degrees=True).T
    rotation = {'medRotation': -medial, 'protraction': yaw, 'tilt': -tilt}[component]
    sweep = np.interp(GRID, degrees, rotation)
    speed = np.degrees((blade[41:261]*blade[40:260].inv()).magnitude())*60
    if measure_ribs:
        return sweep-sweep[0], speed.max(), rib_clearance(parts, frames, np.searchsorted(degrees, GRID))
    return sweep-sweep[0], speed.max()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache', type=Path, default=Path('build/henninger'))
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    parser.add_argument('--plane', choices=DIGEST, default='Frontal')
    parser.add_argument('--component', choices=['medRotation', *EXTRA], default='medRotation')
    args = parser.parse_args()
    if args.component in EXTRA and args.plane != 'Frontal':
        parser.error('Tilt and protraction references are available for frontal raises only')
    cache = args.cache/args.plane
    if args.component in EXTRA:
        cache = cache/args.component
    curves = reference(cache, args.plane, args.component)
    predicted, peak, gaps = simulate(args.build, args.plane, measure_ribs=True, component=args.component)
    print('elevation,mean_deg,sd_deg,render_deg,nearest_rib_mm,inferior_rib_mm')
    np.savetxt('/dev/stdout', np.column_stack((GRID, curves.mean(0), curves.std(0), predicted, gaps)),
               delimiter=',', fmt='%.3f')
    print('curves',len(curves),'individual RMS',np.sqrt(np.mean((curves-predicted)**2)),
          'mean curve RMS',np.sqrt(np.mean((curves.mean(0)-predicted)**2)), 'peak deg/s',peak)
