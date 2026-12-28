"""Convert the CMU pirouette distributed with three.js to Y-up body rotations.

Source https://raw.githubusercontent.com/mrdoob/three.js/dev/examples/models/bvh/pirouette.bvh
Attribution https://mocap.cs.cmu.edu/ (see three.js webgl_loader_bvh.html).
This is a clip-specific transfer, not an SMPL fit.
"""
import argparse
import hashlib
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from .full_body import BODY
else:
    from full_body import BODY


def share_pronation(elbow, wrist):
    """Move axial hand rotation onto the radius in the target T-pose."""
    # This BVH puts most forearm roll in Hand. Insert inverse rotations
    # about the forearm's local X axis. The wrist centre and hand orientation
    # stay fixed, and full_body.skeleton removes this roll from the ulna.
    def roll(rotation):
        q = rotation.as_quat()
        return np.unwrap(2*np.arctan2(q[:,0], q[:,3]))

    existing = roll(elbow)
    limit = np.deg2rad(85.)
    # Smooth saturation avoids a velocity corner at the pronation limit.
    desired = limit*np.tanh((existing+roll(wrist))/limit)
    transfer = Rotation.from_euler('x', desired-existing)
    return elbow*transfer, transfer.inv()*wrist


def convert(path, output):
    data = Path(path).read_bytes()
    if hashlib.sha256(data).hexdigest() != 'bed46806d1c1e03d5165f9bfecadff0a57409522d5d3096b863484b5aef15eaa':
        raise ValueError('expected the original three.js CMU pirouette BVH')
    hierarchy, motion = data.decode().split('MOTION')
    names = [line.split()[1] for line in hierarchy.splitlines()
             if line.strip().startswith(('ROOT ', 'JOINT '))]
    frames, timing, *rows = motion.strip().splitlines()
    n = int(frames.split()[-1])
    fps = 1/float(timing.split()[-1])
    values = np.loadtxt(rows).reshape(n, 1+len(names), 3)
    rotations = {name: Rotation.from_euler('ZYX' if i == 0 else 'ZXY',
                                          values[:,i+1], degrees=True)
                 for i,name in enumerate(names)}
    # Both skeletons are Y-up, left +X, arms extended. Compose the two
    # hip joints in hierarchy order. The source has no independent toes.
    joints = {'pelvis': rotations['hip'], 'lumbar': rotations['abdomen'],
              'chest': rotations['chest'], 'neck': rotations['neck'],
              'head': rotations['head']}
    for side in 'LR':
        prefix = side.lower()
        joints['hip.'+side] = rotations[prefix+'Buttock'] * rotations[prefix+'Thigh']
        for target, source in [('knee','Shin'), ('ankle','Foot'), ('clavicle','Collar'),
                               ('shoulder','Shldr'), ('elbow','ForeArm'), ('wrist','Hand')]:
            joints[target+'.'+side] = rotations[prefix+source]
        elbow, wrist = 'elbow.'+side, 'wrist.'+side
        joints[elbow], joints[wrist] = share_pronation(joints[elbow], joints[wrist])
    poses = np.zeros((n,len(BODY),3))
    for name, rotation in joints.items():
        poses[:,BODY.index(name)] = rotation.as_rotvec()
    np.savez(output, poses=poses.reshape(n,-1), trans=values[:,0]*.01, mocap_framerate=fps)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    convert(args.source, args.output)
