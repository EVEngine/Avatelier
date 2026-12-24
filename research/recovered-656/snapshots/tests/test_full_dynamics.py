"""Requires the motion, shoulder_system, hip_tracking and elbow_system drivers."""
from pathlib import Path
import subprocess
import unittest

import numpy as np

from tools.body.core_dynamics import BODY, MASS, constrain, loads, respond, solve
from tools.body.full_body import bind, errors_deg, exercise, skeleton


class CoreDynamics(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.build = Path('build/core')
        cls.joints = bind(subprocess.check_output(
            [cls.build/'avatelier_motion', '--bind-bones'], text=True))[0]
        cls.pose, cls.fps, cls.trans = exercise(cls.joints)

    def test_balance_and_bilateral_tracking(self):
        result, root, data = solve(self.joints, self.pose, self.fps, self.trans,
                                   self.build, planted=True)
        for key in BODY:
            self.assertTrue(np.isfinite(data[key+'_moment_Nm']).all())
        for side in 'LR':
            self.assertGreater(data[side+'_head_gap_mm'].min(), 0.)
            self.assertGreater(data['ankle.'+side+'_ground_N'].min(), 0.)
            self.assertGreater(data['elbow.'+side+'.flexor_N'].max(), 0.)
            self.assertGreater(np.ptp(data['hip_'+side+'_torque_x_Nm']), 1.)
        rms = np.sqrt(np.mean(errors_deg(self.pose, result)**2, axis=0))
        self.assertLess(rms[:22].max(), 1.)
        self.assertLess(data['support_error_mm'].max(), .1)
        self.assertLess(data['ankle_drift_mm'].max(), .1)
        self.assertGreater(data['balance_pitch_deg'].max(), .5)
        frames, xyz = skeleton(self.joints, result, root)
        for key in ('ankle.L', 'ankle.R'):
            self.assertLess(np.ptp(frames[key][:, :3, :3], axis=0).max(), 1e-7)
        self.assertLess(np.abs(xyz[:, 7:9]-xyz[0, 7:9]).max(), .0001)

    def test_static_mass_and_right_hand_load(self):
        self.assertAlmostEqual(MASS.sum(), 1.)
        pose = np.zeros((10, 22, 3))
        root = np.zeros((len(pose), 3))
        free, _, base = loads(self.joints, pose, 60, root)
        heavy, inertia, extra = loads(self.joints, pose, 60, root, payload=2.)
        np.testing.assert_allclose(base['base_force_N'], 70*9.81)
        np.testing.assert_allclose(extra['base_force_N'], 72*9.81)
        np.testing.assert_allclose(free[:, [16,18,20]], heavy[:, [16,18,20]])
        delta = np.linalg.norm(heavy[0]-free[0], axis=1)
        self.assertGreater(delta[17], delta[19])
        self.assertGreater(delta[19], delta[21])
        self.assertGreater(delta[21], 1.)
        self.assertGreater(delta[3], 1.)
        self.assertTrue(np.isfinite(respond(pose, 60, heavy, inertia)).all())
        _, _, planted = loads(self.joints, pose, 60, root, planted=True)
        np.testing.assert_allclose(planted['ankle.L_ground_N']+planted['ankle.R_ground_N'], 70*9.81)

    def test_limits_and_distal_articulation(self):
        pose = np.zeros((10, 22, 3))
        pose[:, 4, 0] = -1.
        pose[:, 10, 0] = np.linspace(0, -.6, len(pose))
        limited = constrain(pose)
        np.testing.assert_allclose(limited[:,4,0], np.deg2rad(-6))
        frames, _ = skeleton(self.joints, limited, np.zeros((10,3)))
        self.assertGreater(np.ptp(frames['toe1_1.L'][:, 1, 2]), .4)
        self.assertAlmostEqual(np.ptp(frames['toe1_1.R'][:, 1, 2]), 0.)
