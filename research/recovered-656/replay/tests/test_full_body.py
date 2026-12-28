"""Integration checks on the actual Avatelier bind rig."""
import json
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from tools.body.full_body import apply, bind, exercise, load_clip, skeleton, track
from tools.body.full_glb import export


class FullBody(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        obj = subprocess.check_output(['build/core/avatelier_motion', '--bind-bones'], text=True)
        cls.j, cls.parts, cls.credits = bind(obj)
        pose, cls.fps, cls.trans = exercise(cls.j)
        cls.pose = track(pose, cls.fps)
        cls.f, cls.xyz = skeleton(cls.j, cls.pose, cls.trans)

    def test_owners(self):
        self.assertEqual(len(self.parts), 228)
        owners = {part[1] for part in self.parts}
        self.assertTrue(owners <= self.f.keys())
        self.assertTrue(self.j.keys() <= self.f.keys())
        for key in owners:
            m = self.f[key][:, :3, :3]
            np.testing.assert_allclose(np.linalg.det(m), 1, atol=1e-10)
            self.assertLess(abs(m.transpose(0, 2, 1) @ m - np.eye(3)).max(), 1e-10)

    def test_connections(self):
        for side, sign in [('.L', 1), ('.R', -1)]:
            ac = self.j['shoulder'+side] + [-sign*.011, .020, -.018]
            for parent, child, pivot in [
                    ('clavicle', 'scapula', ac),
                    ('scapula', 'shoulder', self.j['shoulder'+side]),
                    ('shoulder', 'elbow', self.j['elbow'+side]),
                    ('radius', 'wrist', self.j['wrist'+side]),
                    ('knee', 'ankle', self.j['ankle'+side]),
                    ('ankle', 'toe', self.j['toe'+side])]:
                np.testing.assert_allclose(apply(self.f[parent+side], pivot),
                                           apply(self.f[child+side], pivot), atol=1e-10)
        drift = np.linalg.norm(self.xyz[:, 7:9]-self.xyz[0, 7:9], axis=-1)
        self.assertLess(drift.max(), .001)

    def test_arm_directions(self):
        # Compute directions directly from source rotations, without A-bind correction.
        for k, sign in enumerate([1, -1]):
            r = Rotation.identity(len(self.pose))
            for i in (0, 3, 6, 9, 13+k, 16+k, 18+k):
                r = r * Rotation.from_rotvec(self.pose[:, i])
                if i in (16+k, 18+k):
                    d = self.xyz[:, i+2] - self.xyz[:, i]
                    d /= np.linalg.norm(d, axis=1)[:, None]
                    np.testing.assert_allclose(d, r.apply([sign, 0, 0]), atol=1e-9)

    def test_overhead_pivots(self):
        lift = np.radians(np.linspace(85., 180., 191))
        pose = np.zeros((len(lift),22,3))
        for k, sign in enumerate((1,-1)):
            pose[:,13+k,2] = sign*(.15*lift-.45)
            pose[:,16+k,2] = sign*(lift-np.pi/2)-pose[:,13+k,2]
        frames, xyz = skeleton(self.j, pose, np.zeros((len(lift),3)))
        for k, sign in enumerate((1,-1)):
            tag = ('.L','.R')[k]
            gh = self.j['shoulder'+tag]
            ac = gh+np.array([-.011*sign,.020,-.018])
            blade = frames['scapula'+tag]
            np.testing.assert_allclose(apply(frames['clavicle'+tag], ac), apply(blade, ac), atol=1e-10)
            np.testing.assert_allclose(apply(blade, gh), xyz[:,16+k], atol=1e-10)
            arm = xyz[:,18+k]-xyz[:,16+k]
            arm /= np.linalg.norm(arm, axis=1)[:,None]
            np.testing.assert_allclose(arm[:,1], -np.cos(lift), atol=1e-9)

    def test_source_layouts(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'pose.npz'
            for count in (22, 52, 55):
                x = np.zeros((3, count, 3))
                x[:, -1, 1] = .2
                if count == 55:
                    x[1, 22, 0] = .35
                np.savez(path, poses=x.reshape(3, -1), mocap_frame_rate=60)
                pose, _, trans = load_clip(path, 'y')
                self.assertEqual(pose.shape[1], 53 if count == 55 else count)
                np.testing.assert_allclose(pose[:, min(count, 52)-1, 1], .2)
                frames, _ = skeleton(self.j, pose, trans)
                self.assertTrue(self.j.keys() <= frames.keys())
                if count == 55:
                    chin = np.array([0, 1.55, .07])
                    delta = apply(frames['jaw'], chin)-apply(frames['head'], chin)
                    self.assertLess(delta[1, 1], -.01)
                    np.testing.assert_allclose(delta[0], 0, atol=1e-10)

    def test_glb(self):
        with tempfile.TemporaryDirectory() as directory:
            dest = Path(directory)/'test.glb'
            export(dest, self.parts, self.f, self.fps, self.credits)
            data = dest.read_bytes()
            magic, version, length, size = struct.unpack_from('<4sIII', data)
            self.assertEqual((magic, version, length), (b'glTF', 2, len(data)))
            doc = json.loads(data[20:20+size])
            self.assertIn('BodyParts3D', doc['asset']['copyright'])
            anim = doc['animations'][0]
            self.assertEqual(len(anim['channels']), 2*len(self.parts))
            for s in anim['samplers']:
                self.assertEqual(doc['accessors'][s['output']]['count'], len(self.pose))
