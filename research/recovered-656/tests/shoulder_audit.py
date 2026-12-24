"""Run PYTHONPATH=. python tests/shoulder_audit.py > audit.csv with manifold3d.

Evaluate actual bone transforms used by each tissue regression. Deliberately
outside unittest discovery until simultaneous feasibility has been achieved.
"""
import argparse
import csv
import subprocess
import sys
import unittest
from unittest.mock import patch

import numpy as np

import test_full_thorax as thorax
from tools.body.shoulder_socket import solid

CASES = {
    'latissimus_belly_glide': 'R',
    'coracobrachialis_in_turn': 'R',
    'extended_shoulder_roll': 'R',
    'turn_distal_latissimus': 'LR',
}


def overlap(bones, frames, side):
    collar = 'clavicle.' + side
    blade = 'scapula.' + side
    for c, b in zip(frames[collar], frames[blade], strict=True):
        relative = np.linalg.solve(b, c)[:3].copy()
        relative[:, 3] *= 1000
        volume = (bones[blade] ^ bones[collar].transform(relative)).volume()
        if not np.isfinite(volume):
            raise ValueError('Invalid AC intersection')
        yield max(0., volume)


def audit(name, sides, bones, out, adjust=None):
    poses = []
    solve = thorax.skeleton

    def capture(*args, **kwargs):
        frames, xyz = solve(*args, **kwargs)
        if adjust is not None:
            frames = adjust(frames)
        poses.append(frames)
        return frames, xyz

    with patch.object(thorax, 'skeleton', capture):
        result = unittest.TextTestRunner().run(thorax.Thorax('test_' + name))
    if not poses or result.skipped:
        raise RuntimeError(f'{name} did not exercise the shoulder')
    passed = result.wasSuccessful()
    clear = True
    for call, frames in enumerate(poses):
        for side in sides:
            for index, volume in enumerate(overlap(bones, frames, side)):
                clear &= volume <= 1e-6
                out.writerow([name, call, side, index, volume, int(passed)])
    return clear and passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--glide', action='store_true', help='test offline SC lift with python-fcl')
    parser.add_argument('--share', action='store_true', help='allow GH-centred scapular rotation with --glide')
    args = parser.parse_args()
    if args.share and not args.glide:
        parser.error('--share requires --glide')
    joints, parts, _ = thorax.bind(subprocess.check_output(
        ['build/core/avatelier_motion', '--bind-bones'], text=True))
    bones = {k: solid(v*1000, f) for k, _, v, f, _ in parts
             if k.startswith(('clavicle.', 'scapula.'))}
    out = csv.writer(sys.stdout)
    out.writerow(['case', 'call', 'side', 'sample', 'overlap_mm3', 'tissue_case_pass'])
    adjust = None
    if args.glide:
        from tools.body.acromial_glide import glide

        def adjust(frames):
            return glide(joints, parts, frames, share=args.share)[0]

    results = [audit(name, sides, bones, out, adjust) for name, sides in CASES.items()]
    return int(not all(results))


if __name__ == '__main__':
    sys.exit(main())
