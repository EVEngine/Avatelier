import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from tools.body.clavicle_reference import clavicle_frame, estimate, paths, GRID


class ClavicleReference(unittest.TestCase):
    def test_direction_and_twist(self):
        directions = np.array([[-.2, .02, -.09], [-.19, .05, -.03]])
        axes = np.tile([-1., 0., 0.], (2, 1))
        unit = directions / np.linalg.norm(directions, axis=1)[:, None]
        np.testing.assert_allclose(clavicle_frame(directions).apply(axes), unit)
        twist = Rotation.from_euler('X', [[.1], [.7]])
        np.testing.assert_allclose((clavicle_frame(directions)*twist).apply(axes), unit)

    def test_exclude_plane_preserve_initial_pose(self):
        sc = np.array([.02, 1.4, .06])
        ac = sc + [-.18, .04, -.09]
        direction = Rotation.from_euler('YZX', (GRID-30)[:, None]*[-.002, -.001, .004])
        raw = {'a': direction, 'b': direction, 'held': Rotation.identity(len(GRID))}
        calculated = estimate(sc, ac, ac, raw, 'held')
        np.testing.assert_allclose(calculated[0], ac)
        np.testing.assert_allclose(np.linalg.norm(calculated-sc, axis=1), np.linalg.norm(ac-sc))
        baseline = np.tile(ac, (len(GRID), 1))
        expected = paths(sc, ac, baseline, direction)['anchored']
        np.testing.assert_allclose(calculated, expected)
        self.assertLess(calculated[-1, 2], ac[2])
        self.assertGreater(calculated[-1, 1], ac[1])
