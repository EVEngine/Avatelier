import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from tools.body.scapula_holdout import GRID, excursion, sample


class ScapulaHoldout(unittest.TestCase):
    def test_landmarks_cancel(self):
        blade = Rotation.from_euler('YZX', [[40, -15, 10], [35, -40, -5]], degrees=True)
        offset = Rotation.from_rotvec([.5, -.3, .7])
        np.testing.assert_allclose(excursion(blade * offset).as_matrix(),
                                   excursion(blade).as_matrix(), atol=1e-14)

    def test_actual_elevation_and_no_extrapolation(self):
        angles = np.array([25, 48, 125])
        blade = Rotation.from_euler('z', angles, degrees=True)
        np.testing.assert_allclose(sample(angles, blade).magnitude(), np.radians(GRID))
        for invalid in ([35, 48, 125], [25, 48, 115], [25, 24, 125]):
            with self.assertRaises(ValueError):
                sample(invalid, blade)
