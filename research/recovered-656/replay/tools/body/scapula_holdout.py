"""Ludewig et al. mean bone-pin curves, Spartacus dataset #11 (12 shoulders).

Compare spatial excursions of mean orientations, not individual trajectories.
The synthetic sweep supplies no measured timing or clavicle motion.
"""
import argparse
from hashlib import sha256
from pathlib import Path
from urllib.request import urlopen

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from .scapula_reference import simulate_frames

BASE = ('https://raw.githubusercontent.com/Spartacus-shoulder-kinematics-dataset/'
        'shoulder-kinematics/ec0677cf0b8b7522dd64e44f6e20a0127e412544/spartacus/'
        'data/%2311_Ludewig_et_al/')
PLANES = ('Frontal', 'Sagittal', 'Scapular')
COMPONENTS = ('medRotation', 'protraction', 'tilt')
GRID = np.arange(30, 121, 5)


def joint_curves(cache, joint, components, checksum):
    cache.mkdir(parents=True, exist_ok=True)
    data = {}
    digest = sha256()
    for component in components:
        for plane in PLANES:
            path = cache / f'{joint}_{component}_elevation{plane}.csv'
            if not path.exists():
                with urlopen(BASE + path.name, timeout=30) as response:
                    path.write_bytes(response.read())
            blob = path.read_bytes()
            digest.update(blob)
            x, y = np.loadtxt(blob.decode('utf-8-sig').splitlines(), delimiter=',').T
            if not np.array_equal(x, GRID):
                raise ValueError(f'bad elevation grid in {path}')
            data[plane, component] = y
    if digest.hexdigest() != checksum:
        raise ValueError('Ludewig curve checksum mismatch')
    return data


def load_curves(cache):
    data = joint_curves(cache, 'ST', COMPONENTS,
                        '4c89d91ec554ab209b64cfde389f568948e2d3d98355fedc5bd671ddad04ebd8')
    # Intrinsic ISB YXZ expressed in display axes Y, Z, -X.
    return {p: Rotation.from_euler('YZX', np.column_stack((
        data[p, 'protraction'], data[p, 'medRotation'], -data[p, 'tilt'])), degrees=True)
        for p in PLANES}


def excursion(rotation):
    # A fixed change of scapular landmarks cancels on the right.
    return rotation * rotation[0].inv()


def sample(elevation, blade):
    if np.any(np.diff(elevation) <= 0):
        raise ValueError('expected a strictly increasing elevation sweep')
    return Slerp(elevation, blade)(GRID)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache', type=Path, default=Path('build/ludewig'))
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    args = parser.parse_args()
    print('plane,elevation_deg,error_deg,ref_x,ref_y,ref_z,model_x,model_y,model_z')
    for plane, reference in load_curves(args.cache).items():
        _, elevation, blade, *_ = simulate_frames(args.build, plane)
        ref = excursion(reference)
        model = excursion(sample(elevation, blade))
        error = np.degrees((model * ref.inv()).magnitude())
        for row in np.column_stack((GRID, error, ref.as_rotvec(degrees=True),
                                    model.as_rotvec(degrees=True))):
            print(plane, *row, sep=',')


if __name__ == '__main__':
    main()
