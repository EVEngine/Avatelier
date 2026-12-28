"""Regression checks on the same meshes and frame convention as full_body."""
import os
from pathlib import Path
import subprocess
import unittest

import numpy as np

from tools.body.core_dynamics import loads, respond
from tools.body.fibre_network import Network, hip_slide
from tools.body.full_body import bind, exercise, load_clip, skeleton
from tools.body.ground_replay import Ground
from tools.body.tissue_view import snapshot, _volume6, _bulge, bind_volumes


def inside_count(points, triangles):
    """Odd-even ray count on the displayed bone, excluding muscle attachment poles."""
    a, b, c = triangles.transpose(1,0,2)
    u, w = b-a, c-a
    det = u[:,0]*w[:,1]-u[:,1]*w[:,0]
    valid = abs(det)>1e-13
    det[~valid] = 1.
    total = 0
    for p in points:
        dx, dy = p[0]-a[:,0], p[1]-a[:,1]
        s = (dx*w[:,1]-dy*w[:,0])/det
        r = (dy*u[:,0]-dx*u[:,1])/det
        hits = valid & (s>=0) & (r>=0) & (s+r<=1) & (a[:,2]+s*u[:,2]+r*w[:,2]>p[2])
        total += np.count_nonzero(hits)%2
    return total


def lateral_clearance(band, thigh, basis, sign):
    """Smallest signed lateral gap from band vertices to the outer thigh surface."""
    vertices, faces = thigh
    a, b, c = (vertices @ basis)[faces].transpose(1, 0, 2)
    e, f = b-a, c-a
    det = e[:, 1]*f[:, 2]-e[:, 2]*f[:, 1]
    # Only intersect triangles whose sagittal bounds cover the query vertex.
    p = band @ basis
    low = np.minimum(np.minimum(a, b), c)
    high = np.maximum(np.maximum(a, b), c)
    i, j = np.nonzero((p[:, 1, None] >= low[:, 1]) & (p[:, 1, None] <= high[:, 1]) &
                      (p[:, 2, None] >= low[:, 2]) & (p[:, 2, None] <= high[:, 2]) &
                      (abs(det) > 1e-14))
    d = p[i]-a[j]
    u = (d[:, 1]*f[j, 2]-d[:, 2]*f[j, 1])/det[j]
    v = (e[j, 1]*d[:, 2]-e[j, 2]*d[:, 1])/det[j]
    valid = (u >= 0) & (v >= 0) & (u+v <= 1)
    gap = sign*(d[:, 0]-u*e[j, 0]-v*f[j, 0])
    return np.min(gap[valid], initial=np.inf)


class Coupling(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.exe = Path('build/core/avatelier_motion')
        cls.rig = bind(subprocess.check_output([cls.exe, '--bind-bones'], text=True))
        cls.j = cls.rig[0]
        cls.net = Network(cls.exe)
        pose, fps, trans = exercise(cls.j)
        cls.p, cls.fps, cls.t = pose[::3], fps/3, trans[::3]

    def test_spinal_extensor_sharing(self):
        pose = np.zeros((2, 22, 3))
        pose[1, [3, 6, 9], 0] = .15
        roots = np.zeros((2, 3))
        strain, joint, muscle, arm = self.net.paths(self.j, pose, roots, None)
        for side in ('.L', '.R'):
            group = [self.net.names.index(k+side) for k in ('longissimus', 'iliocostalis', 'spinalis')]
            self.assertAlmostEqual(self.net.active_peak[group].sum(), 2500.)
            for idx in group[:2]:
                self.assertAlmostEqual(strain[0, idx], 0.)
                self.assertGreater(strain[1, idx], 0.)
                # The three branches share a single tension. Each more
                # distal level is crossed by one fewer branch.
                moment = []
                for level, count in ((3, 3), (6, 2), (9, 1)):
                    pairs = (muscle == idx) & (joint == level)
                    self.assertEqual(pairs.sum(), count)
                    moment.append(-arm[0, pairs, 0].sum())
                self.assertGreater(moment[0], moment[1])
                self.assertGreater(moment[1], moment[2])
                self.assertGreater(moment[2], 0.)

    def test_regional_extensor_recruitment(self):
        from tools.body.fibre_network import SPINE_SHARES

        pose = np.zeros((12, 22, 3))
        demand = np.zeros_like(pose)
        demand[:, 3, 0] = -30.
        torque, state = self.net.solve(self.j, pose, 60., np.zeros((12, 3)), None, demand)
        branches = state['spine_activation']
        ids = state['spine_indices']
        self.assertEqual(branches.shape, (12, 4, 3))
        self.assertTrue(((branches >= 0.) & (branches <= 1.)).all())
        self.assertGreater(branches[:, :, 0].mean(), branches[:, :, 2].mean())
        self.assertLess(torque[-1, 3, 0], -20.)
        np.testing.assert_allclose(state['activation'][:, ids], branches @ SPINE_SHARES)
        # At rest, shear and passive tension vanish.
        expected = (branches @ SPINE_SHARES)*self.net.active_peak[ids]
        np.testing.assert_allclose(state['tension_N'][:, ids], expected, atol=1e-9)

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

    def test_teres_virtual_work(self):
        # A pure frontal rotation about Z at fixed clavicle/blade isolates
        # the humeral moment arm from motion of the attachment frame.
        h = 1e-5
        p = np.zeros((3,22,3))
        p[:,14,2] = .25
        p[:,17,2] = -.13 + np.array([-h,0.,h])
        idx = self.net.names.index('teres_major.R')
        self.assertIn('teres_major.R', self.net.pulleys)
        strain, joint, muscle, arms = self.net.paths(self.j,p,np.zeros((3,3)),np.full((3,2),.32))
        derivative = (strain[2,idx]-strain[0,idx])*self.net.length[idx]/(2*h)
        arm = arms[1,(joint==17)&(muscle==idx),2].sum()
        self.assertAlmostEqual(arm, -derivative, places=7)

    def test_posterior_teres_clearance(self):
        # Local rotations sampled from the controller at 30, 90 and 140 degrees.
        pose = np.zeros((3,22,3))
        for k, sign in enumerate((-1,1)):
            pose[:,13+k,2] = sign*np.array([.37092344,.21136509,.07466567])
            pose[:,16+k,2] = sign*np.array([.67659525,-.21028823,-.94568969])
        blades = np.repeat([[.04179156],[.35617109],[.6447543]],2,axis=1)
        frames, _ = skeleton(self.j, pose, np.zeros((3,3)), blades)
        volumes = bind_volumes(self.exe)
        for i in range(3):
            meshes = {n:(v,t) for n,v,t,_ in snapshot(self.exe,frames,i,{},volumes)}
            for side in ('.L','.R'):
                previous = None
                for band in ('thoracic','iliac','costal'):
                    name = 'latissimus_'+band+side
                    v, triangles = meshes[name]
                    sheet = v.reshape(2,-1,9,3)
                    if previous is not None:
                        np.testing.assert_allclose(sheet[:,:,0], previous, atol=1e-7)
                    previous = sheet[:,:,-1]
                    self.assertAlmostEqual(abs(_volume6(v,triangles))/(6*volumes[name]), 1., places=5)
                    normal = np.cross(np.diff(sheet,axis=1)[:,:,:-1],np.diff(sheet,axis=2)[:,:-1])
                    det = (normal*(sheet[0]-sheet[1])[:-1,:-1]).sum(axis=-1)
                    self.assertTrue((det>0).all() or (det<0).all(), (name,i))
                name = 'teres_major'+side
                v, triangles = meshes[name]
                self.assertAlmostEqual(abs(_volume6(v,triangles))/(6*volumes[name]), 1., places=5)
                key = 'scapula'+side
                bone, faces = next((p,f) for n,_,p,f,_ in self.rig[1] if n == key)
                m = frames[key][i]
                for activation in (0., 1.):
                    belly = _bulge(v, triangles, activation, 0)
                    points = (belly[1:-1]-m[:3,3])@m[:3,:3]
                    count = inside_count(points, bone[faces])
                    self.assertEqual(count, 0, (name,i,activation,count))

    def test_cross_pose_volume(self):
        frames, _ = skeleton(self.j,self.p,self.t)
        volumes = bind_volumes(self.exe)
        for i in (30,60):
            for name,v,tri,_ in snapshot(self.exe,frames,i,{},volumes):
                if name in self.net.names:
                    error = abs(abs(_volume6(v,tri))/(6*volumes[name])-1.)
                    self.assertLess(error,.10,name)

    def test_plantar_load_shift_is_not_slip(self):
        from tools.body.floor_contact import plantar_motion

        parts, frames = [], {}
        for side in ('.L', '.R'):
            for name, offset in [('calcaneus', 0.), ('metatarsal_1', .17)]:
                key = name + side
                parts.append((key, key, np.array([[0., 0., offset]])))
                frame = np.tile(np.eye(4), (40, 1, 1))
                frame[:, 1, 3] = np.linspace(0, .06, 40) if not offset else 0.
                frames[key] = frame
        centres, velocity = plantar_motion(parts, frames, 100.)
        self.assertTrue(np.all(centres[-1, :, 2] - centres[0, :, 2] > .1))
        np.testing.assert_allclose(velocity[:, :, [0, 2]], 0., atol=1e-10)

    @unittest.skipUnless(os.getenv('OVERGROUND_NPZ'), 'requires overground_reference.py clip')
    def test_overground_contacts(self):
        from tools.body.core_dynamics import solve
        from tools.body.floor_contact import sole_motion

        path = os.environ['OVERGROUND_NPZ']
        pose, fps, trans = load_clip(path, 'y')
        adjusted, root, diag = solve(self.j, pose, fps, trans, self.exe.parent,
                                     floor_parts=self.rig[1])
        np.testing.assert_array_equal(diag['estimated_belt_m_s'], 0.)
        frames, _ = skeleton(self.j, adjusted, root)
        height, velocity = sole_motion(self.rig[1], frames, fps)
        # The plates cover only part of the walk. Do not assume that
        # zero force outside the instrumented area means swing.
        with np.load(path) as data:
            loaded = data['scoring_vertical_N'] > 50
            estimate = np.column_stack([diag[f'ankle.{side}_ground_N'] for side in 'LR'])
            target = data['scoring_vertical_N'][loaded]
            self.assertLess(np.abs(estimate[loaded] - target).mean(), 150)
            self.assertGreater(np.corrcoef(estimate[loaded], target)[0, 1], 0.85)
            # Older conversions only contain the vertical load.
            if 'scoring_cop_xz_m' in data:
                measured = data['scoring_cop_xz_m'] + self.j['pelvis'][[0, 2]]
                predicted = np.stack([np.column_stack([diag[f'plantar_{side}_{axis}_m']
                                                      for axis in 'xz']) for side in 'LR'], axis=1)
                distance = np.linalg.norm(predicted - measured, axis=2)
                step = np.linalg.norm(np.diff(predicted, axis=0), axis=2)
                self.assertLess(distance[loaded].mean(), .055)
                self.assertLess(step[loaded[:-1] & loaded[1:]].max(), .015)
        self.assertEqual(loaded.sum(), 216)
        self.assertGreaterEqual(height.min(), -1e-9)
        self.assertLess(height[loaded].max(), .01)
        slip = np.linalg.norm(velocity[:, :, [0, 2]], axis=2)
        stance_speed = slip[loaded[:-1] & loaded[1:]]
        self.assertLess(stance_speed.mean(), .21)
        self.assertLess(stance_speed.max(), .75)
        self.assertLess(height[loaded].mean(), .0025)

    @unittest.skipUnless(os.getenv('GAIT_GRF'), 'requires OpenSim gait')
    def test_floor_recruitment_feedback(self):
        from tools.body.core_dynamics import solve
        from tools.body.floor_contact import sole_motion

        class RecordingNetwork(Network):
            def solve(self, joints, pose, fps, root, blades, demand):
                ankle_loads.append(np.linalg.norm(demand[:, 7:9], axis=2).mean())
                return super().solve(joints, pose, fps, root, blades, demand)

        ankle_loads = []
        path = os.environ['GAIT_GRF']
        pose, fps, trans = load_clip(path, 'y')
        network = RecordingNetwork(self.exe)
        adjusted, root, diag = solve(self.j, pose, fps, trans, self.exe.parent,
                                     network=network, floor_parts=self.rig[1])
        # Check both response passes, not just the final exported demand.
        self.assertEqual(len(ankle_loads), 3)
        self.assertGreater(min(ankle_loads), 5.)
        frames, xyz = skeleton(self.j, adjusted, root)
        _, reference = skeleton(self.j, pose, trans)
        error = np.linalg.norm(xyz - reference, axis=2)
        self.assertLess(error.mean(), .016)
        self.assertLess(error.max(), .07)
        height, _ = sole_motion(self.rig[1], frames, fps)
        with np.load(path) as data:
            loaded = data['grf_N'][:, :, 1] > 50
        self.assertLess(height[loaded].max(), .01)
        self.assertTrue(np.isfinite(diag['base_moment_Nm']).all())
        # Use final recruitment and displayed bones, including the transition
        # out of extension. Preserve both attachment poles and tissue volume.
        volumes = bind_volumes(self.exe)
        for frame in (12, 17, 65):
            activation = dict(zip(network.names, network.state['activation'][frame]))
            slide = network.state['lateral_slide_m'][frame]
            parts = snapshot(self.exe, frames, frame, activation, volumes, lateral_slide_m=slide)
            meshes = {n: (v, t) for n, v, t, _ in parts}
            for col, side in enumerate(('.L', '.R')):
                idx = network.names.index('tensor_fasciae_latae'+side)
                seam = network.lateral[idx][1].copy()
                seam[0] += (1-2*col)*slide[col]
                hip = frames['hip'+side][frame]
                band = meshes['iliotibial_tract'+side][0]
                gap = lateral_clearance(band, meshes['vastus_lateralis'+side],
                                        hip[:3, :3], 1-2*col)
                self.assertGreater(gap, 0., (frame, side))
                self.assertLess(gap, .005, (frame, side))
                anchor = band[0]
                np.testing.assert_allclose(anchor, hip[:3, :3] @ seam+hip[:3, 3], atol=1e-6)
            for key in ('iliacus.L', 'psoas_major.L'):
                v, t = meshes[key]
                self.assertLess(abs(abs(_volume6(v, t))/(6*volumes[key])-1), 1e-6)
                other = 'iliacus.L' if key == 'psoas_major.L' else 'psoas_major.L'
                partner, triangles = meshes[other]
                shell = t[(t.min(axis=1) > 0) & (t.max(axis=1) < len(v)-1)]
                points = np.vstack((v[1:-1], v[shell].mean(axis=1)))
                self.assertEqual(inside_count(points, partner[triangles]), 0, (frame, key))
                line = next(line for line in network.lines if network.names[line[0]] == key)
                for point, parent, bind_point in zip(v[[0,-1]], line[1:3], line[3:5]):
                    matrix = frames[parent][frame]
                    np.testing.assert_allclose(point, matrix[:3,:3] @ bind_point + matrix[:3,3],
                                               atol=1e-6, rtol=0.)
                for name, owner, rest, faces, _ in self.rig[1]:
                    if name not in ('hip_bone.L', 'femur.L'):
                        continue
                    matrix = frames[owner][frame]
                    local = (points-matrix[:3,3]) @ matrix[:3,:3]
                    self.assertEqual(inside_count(local, rest[faces]), 0, (frame, key, name))


    @unittest.skipUnless(os.getenv('GAIT_GRF'), 'requires OpenSim gait')
    def test_inferred_weight_transfer(self):
        from tools.body.core_dynamics import solve
        from tools.body.floor_contact import estimate_belt_speed, sole_motion

        path = os.environ['GAIT_GRF']
        pose, fps, trans = load_clip(path, 'y')
        adjusted, root, diag = solve(self.j, pose, fps, trans, self.exe.parent,
                                  floor_parts=self.rig[1])
        vertical_accel = np.diff(root[:, 1], n=2)*fps**2
        self.assertLess(np.sqrt(np.mean(vertical_accel**2)), 1.7)
        _, reference = skeleton(self.j, pose, trans)
        frames, tracked = skeleton(self.j, adjusted, root)
        error = np.linalg.norm(tracked - reference, axis=-1)
        self.assertLess(error.mean(), .016)
        self.assertLess(error.max(), .07)
        self.assertLess(error[:, 11].max(), .065)
        speed = diag['estimated_belt_m_s'][0]
        self.assertGreater(speed, .5)
        # Translating the same clip into the belt frame must not trigger
        # a second moving-surface correction.
        forward = trans.copy()
        forward[:, 2] += np.arange(len(trans))*speed/fps
        walking, _ = skeleton(self.j, pose, forward)
        self.assertEqual(estimate_belt_speed(self.rig[1], walking, forward, fps), 0.)
        height, _ = sole_motion(self.rig[1], frames, fps)
        # Use the plates only for scoring after the kinematic fit.
        with np.load(path) as data:
            loaded = data['grf_N'][:, :, 1] > 50
            estimate = np.column_stack([diag[f'ankle.{side}_ground_N'] for side in 'LR'])
            target = data['grf_N'][:, :, 1][loaded]
            self.assertLess(np.abs(estimate[loaded] - target).mean(), 80)
            self.assertGreater(np.corrcoef(estimate[loaded], target)[0, 1], 0.85)
            measured = data['cop_m'][:, :, [0, 2]] + self.j['pelvis'][[0, 2]]
        predicted = np.stack([np.column_stack([diag[f'plantar_{side}_{axis}_m']
                                               for axis in 'xz']) for side in 'LR'], axis=1)
        distance = np.linalg.norm(predicted - measured, axis=2)
        self.assertLess(distance[loaded].mean(), .055)
        self.assertLess(distance[loaded].max(), .1)
        self.assertGreaterEqual(height.min(), -1e-9)
        self.assertLess(height[loaded].max(), .01)
        self.assertLess(height[loaded].mean(), .002)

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
