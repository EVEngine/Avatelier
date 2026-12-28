"""Run directly. Original test methods with local imports and a new harness."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation


class IsolatedMotion(unittest.TestCase):
    def test_turn_filter_preserves_uniform_spin(self):
        from floor_contact import smooth_turn

        fps = 120.
        time = np.arange(121)/fps
        pose = np.zeros((len(time), 22, 3))
        pose[:, 0] = Rotation.from_euler('y', 9.*time[:, None]).as_rotvec()
        root = time[:, None]*[.1, .2, -.4]
        smooth, shifted = smooth_turn(pose, root, fps)
        np.testing.assert_allclose(smooth, pose, atol=1e-12)
        np.testing.assert_allclose(shifted, root, atol=1e-12)
        pose[60, [4, 16], 0] = .1
        smooth, _ = smooth_turn(pose, root, fps)
        self.assertLess(smooth[60, 4, 0], .04)
        np.testing.assert_array_equal(smooth[:, 16], pose[:, 16])
        pose[:, 0] = 0.
        np.testing.assert_array_equal(smooth_turn(pose, root, fps)[0], pose)

    def test_flight_requires_ballistic_motion_and_clearance(self):
        from floor_contact import flight_path

        for fps in (60., 120.):
            t = np.arange(-int(fps/2), int(fps/2)+1)/fps
            y = np.maximum(.2-4.905*t*t, 0.)
            centre = np.column_stack((t, 1.+y, .2*t))
            height = np.column_stack((y, y))
            phase, target = flight_path(centre, height, fps)
            middle = np.abs(t) < .1
            np.testing.assert_allclose(phase[middle], 1.)
            np.testing.assert_allclose(target[middle], centre[middle], atol=1e-10)
            np.testing.assert_array_equal(phase[np.abs(t) > .25], 0.)
            planted = height.copy()
            planted[:, 1] = 0.
            np.testing.assert_array_equal(flight_path(centre, planted, fps)[0], 0.)
            centre[:, 1] = 1.+.03*np.cos(5*t)
            np.testing.assert_array_equal(flight_path(centre, height, fps)[0], 0.)


if __name__ == "__main__":
    unittest.main()
