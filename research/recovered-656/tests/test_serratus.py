"""Check the raw contact mesh as well as processed serratus geometry."""
from pathlib import Path
import subprocess
import unittest

import numpy as np

from tools.body.full_body import bind, skeleton
from tools.body.mesh_crossings import self_crossings
from tools.body.tissue_view import bind_volumes, snapshot


class Serratus(unittest.TestCase):
    def test_ordered_slips(self):
        exe = Path('build/core/avatelier_motion')
        joints, _, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        pose = np.zeros((1, 22, 3))
        for k, sign in enumerate((1, -1)):
            pose[0, 13+k, 2] = sign*(np.deg2rad(15.) - .45)
            pose[0, 16+k, 2] = sign*np.deg2rad(-75.) - pose[0, 13+k, 2]
        low, _ = skeleton(joints, pose, np.zeros((1, 3)), np.zeros((1, 2)))
        rest = {key: np.eye(4)[None] for key in low}
        volumes = bind_volumes(exe)
        expected = {f'serratus_anterior_rib{i}.{s}' for i in range(1, 9) for s in 'LR'}
        for label, frames in [('rest', rest), ('low', low)]:
            raw, seen = {}, set()
            for key, v, f, _ in snapshot(exe, frames, 0, {}, volumes, native_meshes=raw):
                if key not in expected:
                    continue
                seen.add(key)
                a, b = raw[key]
                with self.subTest(pose=label, slip=key):
                    self.assertEqual(self_crossings(a[b]), 0)
                    self.assertEqual(self_crossings(v[f]), 0)
            self.assertEqual(seen, expected)

    def test_display_costal_origins(self):
        from tools.body.tissue_view import _frame_input, _decode_tissues
        command = ['build/core/avatelier_motion', '--costal-fit']
        joints, parts, _ = bind(subprocess.check_output(command + ['--bind-bones'], text=True))
        ribs = {k: (owner, v) for k, owner, v, _, _ in parts if k.startswith('rib')}
        rows = subprocess.check_output(command + ['--bind-fibres'], text=True).splitlines()
        volumes = {row.split()[0]: float(row.split()[-1]) for row in rows}
        pose = np.zeros((1, 22, 3))
        pose[0, 9] = [.15, -.2, .08]
        frames, _ = skeleton(joints, pose, np.zeros((1, 3)))
        obj = subprocess.check_output(command + ['--tissue-frames'], text=True,
                                      input=_frame_input(frames, 0))
        seen = set()
        for key, v, f, _ in _decode_tissues(obj, {}, volumes):
            if not key.startswith('serratus_anterior_rib'):
                continue
            owner, points = ribs[key.removeprefix('serratus_anterior_')]
            transform = frames[owner][0]
            origin = (v[0]-transform[:3, 3]) @ transform[:3, :3]
            with self.subTest(slip=key):
                self.assertLess(np.linalg.norm(points-origin, axis=1).min(), 1e-6)
                self.assertEqual(self_crossings(v[f]), 0)
            seen.add(key)
        self.assertEqual(len(seen), 16)

    def test_windowed_glide(self):
        from tools.body.serratus_glide import replay
        from tools.body.tissue_view import _volume6
        exe = Path('build/core/avatelier_motion')
        pose = np.zeros((3, 22, 3))
        pose[:, 14, 2] = [.01, .02, .03]
        motion = dict(local_rad=pose, root_m=np.zeros((3, 3)),
                      blades=np.full((3, 2), .15))
        joints, parts, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        frames, _ = skeleton(joints, pose, motion['root_m'], motion['blades'])
        ribs = {k: v for k, _, v, _, _ in parts if k.startswith('rib')}
        rows = subprocess.check_output([exe, '--costal-fit', '--bind-fibres'], text=True).splitlines()
        volumes = {r.split()[0]: float(r.split()[-1]) for r in rows}
        seen = set()
        for name, world, faces in replay(exe, motion, slice(None)):
            seen.add(name)
            with self.subTest(slip=name):
                self.assertEqual(world.shape, (3, 242, 3))
                for pole, owner in [(0, 'upper_chest'), (-1, 'scapula'+name[-2:])]:
                    m = frames[owner]
                    local = ((world[:, pole, None]-m[:, None, :3, 3]) @ m[:, :3, :3])[:, 0]
                    np.testing.assert_allclose(local, np.broadcast_to(local[0], local.shape), atol=1e-9)
                    if pole == 0:
                        rib = ribs[name.removeprefix('serratus_anterior_')]
                        self.assertLess(np.linalg.norm(rib-local[0], axis=1).min(), 1e-6)
                for x in world:
                    self.assertEqual(self_crossings(x[faces]), 0)
                    self.assertAlmostEqual(abs(_volume6(x, faces))/(6*volumes[name]), 1., places=5)
        self.assertEqual(len(seen), 16)

    def test_shared_slip_contact(self):
        from tools.body.serratus_glide import replay
        from tools.body.mesh_crossings import sampled_overlap
        from tools.body.tissue_view import _volume6
        exe = Path('build/core/avatelier_motion')
        motion = dict(local_rad=np.zeros((1, 22, 3)), root_m=np.zeros((1, 3)),
                      blades=np.zeros((1, 2)))
        def solve(enabled):
            return {k: (v[0], f) for k, v, f in replay(exe, motion, slice(None), separate=enabled)}

        before, after = solve(False), solve(True)
        self.assertEqual(before.keys(), after.keys())
        for key, (x, f) in before.items():
            y, t = after[key]
            with self.subTest(slip=key):
                np.testing.assert_array_equal(f, t)
                np.testing.assert_array_equal(x[[0, -1]], y[[0, -1]])
                self.assertAlmostEqual(_volume6(y, t)/_volume6(x, f), 1., places=5)
                self.assertEqual(self_crossings(y[t]), 0)
        for side in ('.L', '.R'):
            def overlap(data):
                a, b = (data[f'serratus_anterior_rib{i}{side}'] for i in (7, 8))
                return sampled_overlap(a[0][a[1]], b[0][b[1]])[0]
            self.assertGreater(overlap(before), 0.)
            self.assertLess(overlap(after), overlap(before))

    def test_redistribution_preserves_poles_and_sections(self):
        from tools.body.serratus_glide import _centres, _redistribute
        angles = np.arange(24)*np.pi/12
        circle = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(24)))
        rings = circle[None] + np.arange(1, 11)[:, None, None]*[0., 0., 1.]
        rest = np.vstack(([0., 0., 0.], rings.reshape(-1, 3), [0., 0., 11.]))
        moved = rest.copy()
        moved[-25:-1, 2] -= .8
        before = moved.copy()
        _redistribute(rest, moved)
        np.testing.assert_array_equal(moved[[0, -1]], before[[0, -1]])
        np.testing.assert_allclose(moved[:, :2], before[:, :2], atol=1e-14)
        np.testing.assert_allclose(np.diff(_centres(moved)[:, 2]), 1.)
