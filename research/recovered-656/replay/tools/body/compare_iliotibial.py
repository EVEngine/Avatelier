"""Compare TFL excursion on replayed local rotations with OpenSim Gait2392.

Requires the optional OpenSim Python bindings and a local Gait2392 model.
The reference has a single knee DOF, so only sagittal knee flexion is used
on the OpenSim side. The procedural model retains the replay's full rotation.
"""
import argparse
import subprocess
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from .fibre_network import Network, lateral_lengths
    from .full_body import bind
else:
    from fibre_network import Network, lateral_lengths
    from full_body import bind


def excursion_error(model, state, network, joints, pose, side, slide=None):
    suffix, hip, sign = ('l', 1, -1) if side == '.L' else ('r', 2, 1)
    coordinates = [model.getCoordinateSet().get(key+'_'+suffix) for key in
                   ('hip_flexion', 'hip_adduction', 'hip_rotation', 'knee_angle')]
    muscle = model.getMuscles().get('tfl_'+suffix)

    def length(values):
        for coordinate, value in zip(coordinates, values):
            coordinate.setValue(state, float(value), False)
        model.realizePosition(state)
        return muscle.getLength(state)

    # Avatelier left/up/forward to OpenSim forward/up/right.
    basis = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]])
    rotations = Rotation.from_rotvec(pose[:, hip]).as_matrix()
    angles = Rotation.from_matrix(basis @ rotations @ basis.T).as_euler('ZXY')*[1, sign, sign]
    rest = length(np.zeros(4))
    proximal = np.array([length((*q, 0.)) for q in angles])-rest
    full = np.array([length((*q, -k)) for q, k in zip(angles, pose[:, hip+3, 0])])-rest

    index = network.names.index('tensor_fasciae_latae'+side)
    args = ((joints['hip'+side], joints['knee'+side]), joints['crown'][1]/1.75,
            *network.lateral[index])
    neutral = np.zeros((1, 3))
    a0, b0 = lateral_lengths((neutral, neutral), *args)
    if slide is not None:
        centres, scale, origin, seam, tip, guides = args
        moving = seam + slide[:, hip-1, None]*[-sign, 0., 0.]
        args = centres, scale, origin, moving, tip, guides
    a, b = lateral_lengths((pose[:, hip], pose[:, hip+3]), *args)
    return 1000*np.column_stack((a-a0-proximal, b-b0-(full-proximal), a+b-a0-b0-full))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('motions', type=Path, nargs='+')
    parser.add_argument('--exe', default='build/core/avatelier_motion')
    parser.add_argument('--with-slide', action='store_true',
                        help='Read lateral_slide_m from fibres.npz beside each motion')
    args = parser.parse_args()
    import opensim
    opensim.Logger.setLevelString('error')
    model = opensim.Model(str(args.model))
    state = model.initSystem()
    network = Network(args.exe)
    joints = bind(subprocess.check_output([args.exe, '--bind-bones'], text=True))[0]
    print('motion frames hip_MAE_mm knee_MAE_mm total_MAE_mm')
    for path in args.motions:
        with np.load(path) as data:
            pose = data['local_rad']
        slide = None
        if args.with_slide:
            with np.load(path.with_name('fibres.npz')) as data:
                slide = data['lateral_slide_m']
            if slide.shape != (len(pose), 2) or not np.isfinite(slide).all():
                raise ValueError(f'Invalid L/R junction displacement for {path}')
        errors = np.vstack([excursion_error(model, state, network, joints, pose, side, slide)
                            for side in ('.L', '.R')])
        print(path, len(pose), *np.round(np.abs(errors).mean(axis=0), 3))


if __name__ == '__main__':
    main()
