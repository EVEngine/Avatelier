import unittest
from importlib.util import find_spec

import numpy as np
from scipy.spatial.transform import Rotation

from tools.body.scapula_clearance import clearance, interval_gaps, refine, surface


@unittest.skipUnless(find_spec('fcl'), 'optional python-fcl')
class SurfaceClearance(unittest.TestCase):
    def setUp(self):
        self.faces = np.array([[0, 1, 2]])
        self.vertices = np.array([[0., 0., 0.], [.01, 0., 0.], [0., .01, 0.]])
        self.blade = surface([(self.vertices, self.faces)])
        self.chest = surface([(self.vertices+[0., 0., .03], self.faces),
                              (self.vertices, self.faces)])

    def test_second_mesh_and_collision(self):
        self.assertAlmostEqual(clearance(self.blade, self.chest, Rotation.identity(),
                                         np.array([0., 0., .002])), 2.)
        self.assertEqual(clearance(self.blade, self.chest, Rotation.identity(),
                                   np.zeros(3)), 0.)

    def test_midpoint_collision_visible(self):
        pos = np.array([[.1, 0., -.002], [.1, 0., .002]])
        gaps = interval_gaps(self.blade, self.chest, np.array([-.1, 0., 0.]),
                             pos[0], Rotation.identity(2), pos)
        # Both endpoints translate the triangle away from the origin.
        self.assertGreater(gaps[0, 0], 80.)
        pos[:, 0] = 0.
        gaps = interval_gaps(self.blade, self.chest, np.array([-.1, 0., 0.]),
                             pos[0], Rotation.identity(2), pos)
        self.assertAlmostEqual(gaps[0, 0], 0.)

    def test_safe_input_keeps_original_orientation(self):
        path = np.tile([0., 0., .004], (5, 1))
        rot, centres, gaps = refine(self.blade, self.chest, np.array([-.2, 0., .004]),
                                    path[0], Rotation.identity(5), path,
                                    Rotation.from_rotvec(np.tile([.1, 0., 0.], (5, 1))), path)
        np.testing.assert_allclose(rot.as_rotvec(), 0., atol=1e-10)
        np.testing.assert_allclose(centres, path)
        np.testing.assert_allclose(gaps, 4.)
