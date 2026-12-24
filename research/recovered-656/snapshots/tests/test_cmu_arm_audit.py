"""Independent CMU 01_01 arm directions, separate from pirouette retargeting."""
import os
from pathlib import Path
import unittest

import numpy as np

from tools.body.cmu_arm_audit import angle, audit


class ArmAudit(unittest.TestCase):
    def test_angle_includes_reversals(self):
        axes = np.eye(3)
        np.testing.assert_allclose(angle(axes, [axes[0], axes[2], -axes[2]]), [0, 90, 180])

    @unittest.skipUnless(os.getenv('CMU_01_01_BVH'), 'requires fairmotion 01_01.bvh')
    def test_held_out_direction_and_speed(self):
        rows = list(audit(Path(os.environ['CMU_01_01_BVH']), Path('build/core')))
        self.assertEqual([row[0] for row in rows], ['L', 'R'])
        for side, fps, target, actual in rows:
            with self.subTest(side=side):
                self.assertEqual(target.shape, (2751, 3))
                self.assertAlmostEqual(fps, 120., places=3)
                np.testing.assert_allclose(np.linalg.norm(actual, axis=1), 1.)
                # Baseline regression guards, not physiological tolerances.
                self.assertLess(np.sqrt(np.mean(angle(target, actual)**2)), 1.1)
                ref, measured = [fps*angle(x[:-1], x[1:]) for x in (target, actual)]
                self.assertLess(np.sqrt(np.mean((ref-measured)**2)), 39.)
