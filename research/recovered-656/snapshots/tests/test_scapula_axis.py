import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from tools.body.scapula_axis import GRID, fit_axis, geometry, trial


class AxisExperiment(unittest.TestCase):
    def test_constant_spatial_axis(self):
        slope = np.array([-.004, .001, -.003])
        data = (GRID - 30)[:, None] * slope
        fitted = fit_axis(np.stack([data + .01, data - .01]))
        np.testing.assert_allclose(fitted, slope)
        start = Rotation.from_rotvec([.4, .1, -.1])
        blade = Rotation.from_rotvec(data) * start
        result = trial(GRID, blade, fitted)
        np.testing.assert_allclose(result.as_matrix(), blade.as_matrix(), atol=1e-12)

    def test_preserves_moving_ac(self):
        ac = np.array([-.17, 1.42, -.04])
        matrices = np.tile(np.eye(4), (len(GRID), 1, 1))
        matrices[:, 1, 3] = GRID / 2000
        matrices[:, :3, :3] = Rotation.from_euler('z', GRID[:, None], degrees=True).as_matrix()
        rotation = Rotation.from_euler('y', GRID[:, None], degrees=True)
        shift = geometry(GRID, matrices, ac, rotation)
        np.testing.assert_allclose(rotation.apply(ac) + shift,
                                   (matrices @ np.r_[ac, 1])[:, :3], atol=1e-12)


class CoupledSweep(unittest.TestCase):
    def test_swing_and_turn_clear_obstacle_without_stretch(self):
        from itertools import product
        from tools.body.scapula_coupled import coupled
        sc = np.zeros(3)
        ac = np.array([-.2, 0., 0.])
        cube = np.array(list(product([-1., 1.], repeat=3)))
        ribs = cube * .1 + [-.2, 0., .1]
        blade = cube * .005 + [-.15, 0., -.01]
        angle = np.linspace(0, -.25, 8)
        target = Rotation.from_euler('y', angle[:, None])
        centres = np.tile(ac, (8, 1))
        self.assertGreater(target[-1].apply(blade-ac)[:, 2].max(), 0.)
        rot, path, gap = coupled(sc, ac, target, centres, blade, ribs)
        np.testing.assert_allclose(np.linalg.norm(path-sc, axis=1), .2, atol=1e-12)
        np.testing.assert_allclose(path[0], ac, atol=1e-12)
        self.assertGreaterEqual(gap.min(), .001-1e-8)
        for r, centre in zip(rot, path):
            self.assertLessEqual((r.apply(blade-ac)+centre)[:, 2].max(), -.001+1e-8)

    def test_reach_shares_motion_with_clavicle(self):
        from itertools import product
        from tools.body.scapula_coupled import coupled
        sc = np.zeros(3)
        ac = np.array([-.2, 0., 0.])
        gh = ac + [0., -.02, -.01]
        cube = np.array(list(product([-1., 1.], repeat=3)))
        ribs = cube * .1 + [-.2, 0., .1]
        blade = cube * .005 + [-.15, 0., -.03]
        wrists = gh + np.column_stack((np.zeros(8), -.6+np.linspace(0., .004, 8),
                                        np.zeros(8)))
        rot, path, gap = coupled(sc, ac, Rotation.identity(8), np.tile(ac, (8, 1)),
                                 blade, ribs, reach=(gh, wrists, .6))
        np.testing.assert_allclose(np.linalg.norm(path-sc, axis=1), .2, atol=1e-12)
        np.testing.assert_allclose(np.linalg.norm(path+rot.apply(gh-ac)-wrists, axis=1),
                                   .6, atol=1e-9, rtol=0)
        self.assertGreaterEqual(gap.min(), .001-1e-8)

    def test_aim_preserves_length_and_twist(self):
        from tools.body.shoulder_reach import aim
        arm = Rotation.from_euler('x', [[45.]], degrees=True)
        direction = np.array([[.6, 0., 0.]])
        result, degrees = aim(arm, direction, np.array([[0., .7, 0.]]))
        np.testing.assert_allclose(result.apply(direction), [[0., .6, 0.]], atol=1e-12)
        np.testing.assert_allclose(degrees, [90.])
        with self.assertRaises(ValueError):
            aim(arm, direction, -direction)
