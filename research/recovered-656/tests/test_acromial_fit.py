"""Bilateral joint-space and attachment checks on actual exported meshes."""
import subprocess
import unittest
from importlib.util import find_spec
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from tools.body.full_body import bind, skeleton
from tools.body.mesh_crossings import crossing_count
from tools.body.tissue_view import bind_volumes, snapshot


class AcromialFit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.exe = Path('build/core/avatelier_motion')
        cls.joints, parts, _ = bind(subprocess.check_output([cls.exe, '--bind-bones'], text=True))
        cls.meshes = {key: (v, f) for key, _, v, f, _ in parts}

    def test_shared_display_frame(self):
        for side in ('.L', '.R'):
            c, cf = self.meshes['clavicle'+side]
            v, f = self.meshes['scapula'+side]
            self.assertEqual(crossing_count(c[cf], v[f]), 0)
            gap = cKDTree(v).query(c)[0].min()*1000
            self.assertGreater(gap, 1.)
            self.assertLess(gap, 4.)

    @unittest.skipUnless(find_spec('manifold3d'), 'optional mesh intersection dependency')
    def test_resting_delt_and_trap(self):
        from tools.body.shoulder_socket import solid, bone_gap
        frames, _ = skeleton(self.joints, np.zeros((1, 22, 3)), np.zeros((1, 3)))
        meshes = {k: (v, f) for k, v, f, _ in snapshot(
            self.exe, frames, 0, {}, bind_volumes(self.exe))}
        for side in ('.L', '.R'):
            v, f = self.meshes['clavicle'+side]
            bone = solid(v*1000, f)
            frame = frames['clavicle'+side][0]
            for muscle in ('trapezius_upper', 'deltoid_anterior'):
                with self.subTest(side=side, muscle=muscle):
                    q, t = meshes[muscle+side]
                    body = solid((q-frame[:3, 3]) @ frame[:3, :3]*1000, t)
                    self.assertLess(bone_gap(bone, body), .1)
                    self.assertLess((bone ^ body).volume(), 1.)
