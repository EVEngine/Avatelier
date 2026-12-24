"""Regression checks on the same meshes and frame convention as full_body."""
import os
from pathlib import Path
import subprocess
import unittest

import numpy as np

from tools.body.core_dynamics import loads, respond
from tools.body.fibre_network import Network
from tools.body.full_body import bind, exercise, load_clip, skeleton
from tools.body.ground_replay import Ground
from tools.body.tissue_view import snapshot, _volume6


class Coupling(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.exe = Path('build/core/avatelier_motion')
        cls.rig = bind(subprocess.check_output([cls.exe, '--bind-bones'], text=True))
        cls.j = cls.rig[0]
        cls.net = Network(cls.exe)
        pose, fps, trans = exercise(cls.j)
        cls.p, cls.fps, cls.t = pose[::3], fps/3, trans[::3]

    def test_recruitment_and_reciprocity(self):
        self.assertEqual(len(self.net.names), 244)
        demand, inertia, _ = loads(self.j,self.p,self.fps,self.t,planted=True)
        args = self.j,self.p,self.fps,self.t,None,demand
        torque, state = self.net.solve(*args)
        unlinked, _ = self.net.solve(*args, fascia=0.)
        self.assertLess(np.linalg.norm(demand-torque), .8*np.linalg.norm(demand))
        self.assertGreater(np.max(abs(torque-unlinked)), .0001)
        np.testing.assert_allclose(torque[:,0], 0., atol=1e-12)
        self.assertTrue((state['tension_N'] >= 0.).all())
        self.assertTrue(((state['activation']>=0.) & (state['activation']<=1.)).all())
        baseline = respond(self.p,self.fps,demand,inertia)
        coupled = respond(self.p,self.fps,demand-torque,inertia)
        self.assertGreater(np.max(abs(coupled-baseline)), .0001)
        # World translation should not change any moment arm or strain.
        shifted, _ = self.net.solve(self.j,self.p,self.fps,self.t+[1.,.25,-2.],None,demand)
        np.testing.assert_allclose(shifted,torque,atol=1e-8)

    def test_attachment_and_activation_volume(self):
        frames, _ = skeleton(self.j,self.p,self.t)
        base = snapshot(self.exe,frames,30,{})
        active = snapshot(self.exe,frames,30,dict.fromkeys(self.net.names,1.))
        self.assertEqual(len(base),324)
        changed = 0
        for (name,v,tri,_),(other,w,_,_) in zip(base,active):
            self.assertEqual(name,other)
            np.testing.assert_array_equal(v[[0,-1]],w[[0,-1]])
            if not np.array_equal(v,w):
                changed += 1
                self.assertIn(name,self.net.names)
                self.assertLess(abs(_volume6(w,tri)/_volume6(v,tri)-1.),1e-6)
        self.assertGreater(changed,200)

    @unittest.skipUnless(os.getenv('GAIT_GRF'), 'set GAIT_GRF to the registered OpenSim clip')
    def test_force_plates(self):
        path = os.environ['GAIT_GRF']
        pose,fps,trans = load_clip(path,'y')
        g = Ground(path,self.rig,len(pose))
        self.assertGreater(g.force[0,0,1],600)
        self.assertLess(g.force[0,1,1],1)
        original = pose.copy()
        aligned,root = g.register(pose,trans,None,fps)
        np.testing.assert_array_equal(pose,original)
        self.assertGreaterEqual(g.height.min(), -1e-8)
        self.assertLess(g.height[g.force[:,:,1]>50].max(), .01)
        _,_,diag = loads(self.j,aligned,fps,root,ground=g)
        for i,s in enumerate('LR'):
            np.testing.assert_allclose(diag['ankle.'+s+'_ground_N'],g.force[:,i,1])
