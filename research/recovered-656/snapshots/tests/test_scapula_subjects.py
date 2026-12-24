import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from tools.body.scapula_axis import training_curves
from tools.body.scapula_subjects import errors, other_subjects


class SubjectAudit(unittest.TestCase):
    def test_missing_range_does_not_renumber_subjects(self):
        data = {i: (np.array([start, 120]), np.array([[0., 0., 0.], [0., -i, 0.]]))
                for i, start in enumerate([30, 41, 20, 30], 1)}
        curves = training_curves(data)
        self.assertEqual(list(curves), [1, 3, 4])
        np.testing.assert_array_equal(other_subjects(curves, 3), [curves[1], curves[4]])
        self.assertEqual(len(other_subjects(curves, 2)), 3)

    def test_common_landmark_offset_and_step_error(self):
        ref = Rotation.from_euler('z', [[1.], [4.], [8.]], degrees=True)
        offset = Rotation.from_rotvec([.3, -.2, .1])
        np.testing.assert_allclose(errors(ref, ref*offset), 0., atol=1e-12)
        np.testing.assert_allclose(errors(ref, Rotation.identity(3)), [[3, 7], [3, 4]])

    def test_transfer_never_uses_held_target(self):
        from tools.body.scapula_subjects import transfer_axis
        from tools.body.scapula_holdout import GRID
        def line(n):
            return (GRID-GRID[0])[:, None]*np.array([n, 0., 0.])
        source = {i: line(i) for i in range(1, 5)}
        target = {i: line(3+.5*i) for i in range(1, 5)}
        target[4] = line(999)
        np.testing.assert_allclose(transfer_axis(source, target, 4), [5, 0, 0])
        del target[4]
        np.testing.assert_allclose(transfer_axis(source, target, 4), [5, 0, 0])

    def test_no_calibration_variation_keeps_population_mean(self):
        from tools.body.scapula_subjects import transfer_axis
        from tools.body.scapula_holdout import GRID
        source = dict.fromkeys(range(4), np.zeros((len(GRID), 3)))
        target = {i: (GRID-GRID[0])[:, None]*np.array([0., i, 0.]) for i in range(4)}
        np.testing.assert_allclose(transfer_axis(source, target, 0), [0, 2, 0])
