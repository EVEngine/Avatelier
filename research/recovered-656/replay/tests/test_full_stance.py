"""Bilateral stance and optional real squat regression."""
import os
from pathlib import Path
import subprocess
import unittest

import numpy as np

from tools.body.core_dynamics import plant_feet, solve
from tools.body.full_body import bind, exercise, load_clip, skeleton, errors_deg


class DoubleSupport(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.build = Path('build/core')
        cls.j, cls.parts, _ = bind(subprocess.check_output(
            [cls.build/'avatelier_motion', '--bind-bones'], text=True))

    def test_asymmetric_span(self):
        pose, _, trans = exercise(self.j)
        anchors = skeleton(self.j, pose[:1], trans[:1])[1][0,7:9]
        pose[:,1,2] += np.linspace(0., .035, len(pose))
        out, root = plant_feet(self.j, pose, trans, None, anchors)
        frames, x = skeleton(self.j, out, root)
        self.assertLess(np.max(np.abs(x[:,7:9]-anchors)), 1e-7)
        for key in ('ankle.L','ankle.R','toe.L','toe.R'):
            self.assertLess(np.ptp(frames[key],axis=0).max(), 1e-7)
        np.testing.assert_array_equal(out[:,4:6], pose[:,4:6])

    def test_heading_does_not_follow_first_sample(self):
        pose = np.zeros((20,22,3))
        trans = np.zeros((20,3))
        pose[0,7,1] = np.radians(20)
        anchors = skeleton(self.j, pose, trans)[1][0,7:9]
        out, _ = plant_feet(self.j, pose, trans, None, anchors)
        reverse, _ = plant_feet(self.j, pose[::-1], trans, None, anchors)
        np.testing.assert_allclose(out, reverse[::-1], atol=1e-10)
        self.assertAlmostEqual(np.degrees(out[0,7,1]), 1., delta=.03)

    @unittest.skipUnless(os.getenv('SQUAT_NPZ'), 'requires OpenCap squat')
    def test_real_squat(self):
        pose, fps, trans = load_clip(os.environ['SQUAT_NPZ'], 'y')
        out, root, diag = solve(self.j, pose, fps, trans, self.build,
                                planted=True, lock_feet=True, hand_parts=self.parts)
        angles = errors_deg(pose, out)
        self.assertLess(np.sqrt((angles[:,[1,2,4,5,16,17,18,19]]**2).mean(0)).max(), 1.)
        self.assertLess(diag['support_error_mm'].max(), 5.)
        self.assertLess(diag['wrist_clearance_deg'].max(), 24.01)
        self.assertGreater(diag['wrist_clearance_deg'].max(), 5.)
        _, xyz = skeleton(self.j,out,root)
        self.assertLess(np.ptp(xyz[:,7:9], axis=0).max(), 1e-7)
        self.assertLess(diag['shoulder_clearance_deg'].max(), 3.01)
        frames, _ = skeleton(self.j, out, root, np.deg2rad(np.column_stack(
            [diag[side+'_blade_deg'] for side in 'LR'])))
        self.assertGreater(hand_gap(self.parts, frames).min(), .005)


def hand_gap(parts, frames):
    """Lower bound on bone separation using supporting planes of both hands."""
    from scipy.spatial import ConvexHull
    hands = []
    for side in ('.L', '.R'):
        vertices = np.vstack([v for _, key, v, *_ in parts if key.endswith(side)
                              and key.split('.')[0].rstrip('123') in
                              ('wrist','index','middle','ring','little','thumb')])
        m = frames['wrist'+side]
        hands.append(m[:,:3,:3] @ vertices[ConvexHull(vertices).vertices].T + m[:,:3,3,None])
    angles = np.radians(np.arange(-90,91,5))
    normals = np.column_stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)))
    return np.maximum.reduce([(n@hands[0]).min(1)-(n@hands[1]).max(1) for n in normals])
