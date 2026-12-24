"""Regression checks for the optional contact solver."""
import subprocess
import unittest
from importlib.util import find_spec

import numpy as np

from tools.body.acromial_glide import envelope, glide
from tools.body.acromial_replay import distances
from tools.body.full_body import apply, bind, skeleton


class Glide(unittest.TestCase):
    def test_temporal_obstacle(self):
        lower = [0., 1., 0.]
        np.testing.assert_allclose(envelope(lower, 2.), [2/3, 1., 2/3])
        np.testing.assert_array_equal(envelope(lower, 0.), lower)
        with self.assertRaises(ValueError):
            envelope(lower, -1.)

    @unittest.skipUnless(find_spec('fcl'), 'optional python-fcl dependency')
    def test_symmetric_lift(self):
        j, parts, _ = bind(subprocess.check_output(
            ['build/core/avatelier_motion', '--bind-bones'], text=True))
        pose = np.zeros((3, 22, 3))
        for k, sign in enumerate((1, -1)):
            pose[:, 13+k, 2] = sign*(np.deg2rad([0, 10, 0]) - .45)
            pose[:, 16+k, 2] = sign*np.deg2rad(-75) - pose[:, 13+k, 2]
        frames, _ = skeleton(j, pose, np.zeros((3, 3)), np.zeros((3, 2)))
        self.assertEqual(min(v for _, _, v in distances(parts, frames)), 0.)
        with self.assertRaises(ValueError):
            glide(j, parts, frames, limit_mm=.5)
        moved, travel = glide(j, parts, frames, weight=2.)
        self.assertGreaterEqual(min(v for _, _, v in distances(parts, moved)), .25)
        for side in ('.L', '.R'):
            key = 'clavicle'+side
            np.testing.assert_allclose(apply(moved[key], j[key]), apply(frames[key], j[key]),
                                       atol=1e-12)
            self.assertGreater(travel[side][1], 0.)
            self.assertLessEqual(travel[side].max(), 4.)
            self.assertIs(moved['scapula'+side], frames['scapula'+side])

        # A larger rise exceeds the available travel on this template.
        pose[1, 13, 2] += np.deg2rad(5.)
        pose[1, 16, 2] -= np.deg2rad(5.)
        extreme, _ = skeleton(j, pose, np.zeros((3, 3)), np.zeros((3, 2)))
        with self.assertRaisesRegex(ValueError, 'No feasible SC lift'):
            glide(j, parts, extreme)
