"""Convert the OpenSim overground walking trial, with forces for scoring only.

Requires opensim 4.6. Supply the three original files from
https://github.com/opensim-org/opensim-core/tree/main/tests/resources
as a directory. The arm-free model provides no upper limb reference.
"""
import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from .gait_reference import BASIS
else:
    from gait_reference import BASIS


def convert(directory, output):
    import opensim

    def source(name, digest):
        path = directory / ('subject_walk_armless_' + name)
        if sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError(f'unexpected source file {path}')
        return path

    model_file = source('18musc.osim', 'c6b53ff7794e1c69c2c6ece6cc4c7abdc6d841950cd3331735d53ecc5a8f8ea5')
    ik = source('coordinates.mot', 'a155aaf7f4dc1e87e4b0e095fbb32b6b5cc0e28acc4cef6f56df3aaf8c034e37')
    forces = source('grfs.mot', 'dc41693bc1d31591158d1bca5ead8d49870175ea6a525821a608c8b1c2603dd1')
    data = np.genfromtxt(ik, skip_header=6, names=True)
    plates = np.genfromtxt(forces, skip_header=6, names=True)
    model = opensim.Model(str(model_file))
    state = model.initSystem()
    coords = model.getCoordinateSet()
    independent = [coords.get(i) for i in range(coords.getSize())
                   if not coords.get(i).isConstrained(state)]
    pose = np.zeros((len(data), 22, 3))
    trans = np.column_stack([data['pelvis_t'+a] for a in 'xyz']) @ BASIS.T

    def world(name):
        transform = model.getBodySet().get(name).getTransformInGround(state)
        matrix = transform.R().asMat33()
        rot = np.array([[matrix.get(i, j) for j in range(3)] for i in range(3)])
        return Rotation.from_matrix(BASIS @ rot @ BASIS.T)

    for frame, row in enumerate(data):
        for coord in independent:
            key = coord.getName()
            value = row[key] if key in ('pelvis_tx','pelvis_ty','pelvis_tz') else np.deg2rad(row[key])
            coord.setValue(state, float(value), False)
        model.realizePosition(state)
        pelvis = world('pelvis')
        pose[frame, 0] = pelvis.as_rotvec()
        pose[frame, [3,6,9]] = (pelvis.inv()*world('torso')).as_rotvec()/3
        for k, side in enumerate(('_l','_r')):
            parent = pelvis
            for slot, body in zip((1,4,7,10), ('femur','tibia','calcn','toes')):
                child = world(body+side)
                pose[frame, slot+k] = (parent.inv()*child).as_rotvec()
                parent = child
            pose[frame, 13+k, 2] = .45*(2*k-1)
            pose[frame, 16+k, 2] = .93*(2*k-1)
            pose[frame, 18+k, 1] = .18*(2*k-1)

    vertical = np.column_stack([np.interp(data['time'], plates['time'],
                                          plates['ground_force_'+side+'_vy']) for side in 'lr'])
    # Align pressure centres with load_clip's initial heading and origin.
    # The scoring code adds the display rig's bind pelvis translation.
    front = Rotation.from_rotvec(pose[0, 0]).apply([0., 0., 1.])
    align = Rotation.from_euler('y', -np.arctan2(front[0], front[2]))
    centres = []
    for side in 'lr':
        xyz = np.column_stack([np.interp(data['time'], plates['time'],
                                        plates[f'ground_force_{side}_p{axis}']) for axis in 'xyz'])
        centres.append(align.apply(xyz @ BASIS.T - trans[0])[:, [0, 2]])
    np.savez(output, scoring_cop_xz_m=np.stack(centres, axis=1), poses=pose.reshape(len(data), -1), mocap_framerate=100.,
             trans=trans-trans[0], scoring_vertical_N=vertical)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    convert(args.directory, args.output)
