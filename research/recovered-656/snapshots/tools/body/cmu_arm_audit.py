"""Chest-relative upper-arm audit on CMU subject 01, trial 01.

https://raw.githubusercontent.com/facebookresearch/fairmotion/main/tests/data/01_01.bvh
CMU Graphics Lab Motion Capture Database, http://mocap.cs.cmu.edu/
The collar channels are static. This cannot measure scapular accuracy.
"""
import argparse
import hashlib
from pathlib import Path
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from . import core_shoulder, full_body
else:
    import core_shoulder
    import full_body


def read_arms(path):
    source = path.read_bytes()
    if hashlib.sha256(source).hexdigest() != '1d9ee909452ee62784306545cf1fcd634243db1173e0c90cecbed793e50361a8':
        raise ValueError('expected fairmotion CMU 01_01.bvh')
    hierarchy, motion = source.decode().split('MOTION')
    names = [line.split()[1] for line in hierarchy.splitlines()
             if line.strip().startswith(('ROOT ', 'JOINT '))]
    count, timing, *rows = motion.strip().splitlines()
    # The first row is the reference pose with zero root rotation.
    angles = np.loadtxt(rows).reshape(int(count.split()[-1]), -1, 3)[1:, 1:]
    pose = np.zeros((len(angles), len(full_body.BODY), 3))
    for i, prefix in enumerate(('Left', 'Right')):
        for joint, index in [('Shoulder', 13), ('Arm', 16), ('ForeArm', 18), ('Hand', 20)]:
            rotation = Rotation.from_euler('ZYX', angles[:, names.index(prefix+joint)], degrees=True)
            pose[:, index+i] = rotation.as_rotvec()
    return pose, 1 / float(timing.split()[-1])


def audit(path, build):
    pose, fps = read_arms(path)
    joints, _, _ = full_body.bind(subprocess.check_output(
        [build/'avatelier_motion', '--bind-bones'], text=True))
    solved, diag = core_shoulder.solve(pose, fps, build)
    blades = np.radians(np.stack([diag[s+'_blade_deg'] for s in 'LR'], axis=1))
    _, xyz = full_body.skeleton(joints, solved, np.zeros((len(pose), 3)), blades)
    for i, side in enumerate('LR'):
        # The BVH forearm offsets are signed X. Use the actual rendered
        # shoulder-to-elbow vectors so bind alignment enters the error.
        source = Rotation.from_rotvec(pose[:, 13+i]) * Rotation.from_rotvec(pose[:, 16+i])
        target = source.apply([1-2*i, 0, 0])
        arm = xyz[:, 18+i] - xyz[:, 16+i]
        actual = arm / np.linalg.norm(arm, axis=1, keepdims=True)
        yield side, fps, target, actual


def angle(a, b):
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(a, b), axis=1), (a*b).sum(axis=1)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--build', type=Path, default=Path('build/core'))
    args = parser.parse_args()
    for side, fps, target, actual in audit(args.source, args.build):
        error = angle(target, actual)
        speeds = [fps*angle(x[:-1], x[1:]) for x in (target, actual)]
        print(side, len(error), 'direction RMSE (deg)', np.sqrt(np.mean(error**2)),
              'speed RMSE (deg/s)', np.sqrt(np.mean((speeds[1]-speeds[0])**2)))
