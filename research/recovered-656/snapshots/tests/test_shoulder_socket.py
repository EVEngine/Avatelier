import unittest
from importlib.util import find_spec

import numpy as np
from scipy.spatial.transform import Rotation

from tools.body.shoulder_socket import GRID, bone_gap, poses, socket_gaps


class SocketAudit(unittest.TestCase):
    def test_pivot_transport_preserves_world_orientation(self):
        old = Rotation.from_euler('z', GRID[:, None], degrees=True)
        new = Rotation.from_euler('x', GRID[:, None], degrees=True)
        arm = Rotation.from_euler('y', GRID[:, None], degrees=True)
        blade = np.tile(np.eye(4), (len(GRID), 1, 1))
        blade[:, :3, :3] = old.as_matrix()
        shoulder = blade.copy()
        shoulder[:, :3, :3] = arm.as_matrix()
        ac = np.zeros(3)
        gh = np.array([.01, .02, .03])
        path = np.tile([0., .01, 0.], (len(GRID), 1))
        base, isolated, chain = poses(GRID, old, shoulder, blade, new, path, ac, gh)
        np.testing.assert_allclose((new * chain[1]).as_matrix(), arm.as_matrix(), atol=1e-12)
        np.testing.assert_allclose(chain[2], 0.)
        np.testing.assert_allclose(new.apply(isolated[2]), -chain[3], atol=1e-12)
        np.testing.assert_allclose(chain[3], (path + new.apply(gh) - old.apply(gh))*1000,
                                   atol=1e-12)

    @unittest.skipUnless(find_spec('manifold3d'), 'optional geometry dependency')
    def test_ray_gap_is_not_nearest_distance(self):
        from manifold3d import Manifold
        arm = Manifold.cube((20, 20, 20), center=True)
        blade = arm.translate((28, 0, 0))
        self.assertAlmostEqual(bone_gap(blade, arm), 8.)
        gaps = socket_gaps(blade, arm)
        self.assertEqual(len(gaps), 9)
        self.assertGreater(np.median(gaps), 8.)

    def test_transport_keeps_shared_wrist_and_fingers_rigid(self):
        from tools.body.scapula_coupled import transport_arm
        frames = dict.fromkeys(('scapula.R', 'shoulder.R', 'elbow.R', 'wrist.R',
                                'hand.R', 'index1.R'), np.eye(4)[None])
        gh = np.array([-.2, 1.4, 0.])
        rot = Rotation.from_rotvec([[.02, .01, 0.]])
        updated = transport_arm(frames, 'R', gh, rot, np.zeros((1, 3)))
        for key in frames:
            np.testing.assert_array_equal(frames[key], np.eye(4)[None])
            if key != 'scapula.R':
                np.testing.assert_allclose(updated[key][:, :3, 3], rot.apply(gh)-gh)
                np.testing.assert_array_equal(updated[key][:, :3, :3], np.eye(3)[None])
