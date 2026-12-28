# test_full_tissue.py 相关代码片段

按修改记录中的出现顺序提取多行字符串。包含替换前后的片段、试验版本和同次编辑的其他文件片段，未必都属于标题文件。保留缩进，不可直接拼接执行。

## 1

```python
    def test_cross_pose_volume(self):
        frames, _ = skeleton(self.j,self.p,self.t)
        volumes = bind_volumes(self.exe)
        for i in (30,60):
            for name,v,tri,_ in snapshot(self.exe,frames,i,{},volumes):
                if name in self.net.names:
                    error = abs(abs(_volume6(v,tri))/(6*volumes[name])-1.)
                    self.assertLess(error,.10,name)

    @unittest.skipUnless
```

## 2

```python
    @unittest.skipUnless(os.getenv('GAIT_GRF'), 'requires OpenSim gait')
    def test_inferred_weight_transfer(self):
        from tools.body.core_dynamics import solve
        from tools.body.floor_contact import sole_motion

        path = os.environ['GAIT_GRF']
        pose, fps, trans = load_clip(path, 'y')
        adjusted, root, _ = solve(self.j, pose, fps, trans, self.exe.parent,
                                  floor_parts=self.rig[1])
        frames, _ = skeleton(self.j, adjusted, root)
        height, _ = sole_motion(self.rig[1], frames, fps)
        # Use the plates only for scoring after the kinematic fit.
        with np.load(path) as data:
            loaded = data['grf_N'][:, :, 1] > 50
        self.assertGreaterEqual(height.min(), -1e-9)
        self.assertLess(height[loaded].max(), .01)
        self.assertLess(height[loaded].mean(), .002)
```

## 3

```python
        vertical_accel = np.diff(root[:, 1], n=2)*fps**2
        self.assertLess(np.sqrt(np.mean(vertical_accel**2)), 1.7)
        _, reference = skeleton(self.j, pose, trans)
        frames, tracked = skeleton(self.j, adjusted, root)
        error = np.linalg.norm(tracked - reference, axis=-1)
        self.assertLess(error.mean(), .016)
        self.assertLess(error.max(), .082)
```

## 4

```python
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
        self.assertEqual(loaded.sum(), 216)
        self.assertGreaterEqual(height.min(), -1e-9)
        self.assertLess(height[loaded].max(), .01)
        slip = np.linalg.norm(velocity[:, :, [0, 2]], axis=2)
        self.assertLess(slip[loaded[:-1] & loaded[1:]].mean(), .27)
```

## 5

```python
            # Older conversions only contain the vertical load.
            if 'scoring_cop_xz_m' in data:
                measured = data['scoring_cop_xz_m'] + self.j['pelvis'][[0, 2]]
                predicted = np.stack([np.column_stack([diag[f'plantar_{side}_{axis}_m']
                                                      for axis in 'xz']) for side in 'LR'], axis=1)
                distance = np.linalg.norm(predicted - measured, axis=2)
                step = np.linalg.norm(np.diff(predicted, axis=0), axis=2)
                self.assertLess(distance[loaded].mean(), .08)
                self.assertLess(step[loaded[:-1] & loaded[1:]].max(), .015)
```

## 6

```python
            loaded = data['grf_N'][:, :, 1] > 50
            measured = data['cop_m'][:, :, [0, 2]] + self.j['pelvis'][[0, 2]]
        predicted = np.stack([np.column_stack([diag[f'plantar_{side}_{axis}_m']
                                               for axis in 'xz']) for side in 'LR'], axis=1)
        distance = np.linalg.norm(predicted - measured, axis=2)
        self.assertLess(distance[loaded].mean(), .055)
        self.assertLess(distance[loaded].max(), .1)
```

## 7

```python
                start, end = local(a, x), local(b, y)
                if a == 'pelvis' and b == 'hip.L':
                    back = local(b, self.j[b] + [-.009, -.051, -.024])
                    up = np.einsum('nji,nj->ni', bone[:, :3, :3], frames[b][:, :3, 1])
                    guide, _, _ = hip_slide(start, end, back, local(b, self.j[b]), up)
                    end = guide
                elif a == b == 'hip.L' and x[2] > self.j[b][2]:
                    start = guide
                points = np.linspace(start, end, 22)[1:-1]
```

## 8

```python
        # Use final recruitment and displayed bones, including the transition
        # out of extension. Preserve both attachment poles and tissue volume.
        volumes = bind_volumes(self.exe)
        for frame in (12, 17, 65):
            activation = dict(zip(network.names, network.state['activation'][frame]))
            meshes = {n: (v, t) for n, v, t, _ in snapshot(self.exe, frames, frame, activation, volumes)}
            for key in ('iliacus.L', 'psoas_major.L'):
                v, t = meshes[key]
                self.assertLess(abs(abs(_volume6(v,t))/(6*volumes[key])-1), 1e-6)
                for name, owner, rest, faces, _ in self.rig[1]:
                    if name not in ('hip_bone.L', 'femur.L'):
                        continue
                    matrix = frames[owner][frame]
                    local = (v[1:-1]-matrix[:3,3]) @ matrix[:3,:3]
                    self.assertEqual(inside_count(local, rest[faces]), 0, (frame, key, name))
```

## 9

```python
                self.assertLess(abs(abs(_volume6(v, t))/(6*volumes[key])-1), 1e-6)
                line = next(line for line in network.lines if network.names[line[0]] == key)
                for point, parent, bind_point in zip(v[[0,-1]], line[1:3], line[3:5]):
                    matrix = frames[parent][frame]
                    np.testing.assert_allclose(point, matrix[:3,:3] @ bind_point + matrix[:3,3],
                                               atol=1e-6, rtol=0.)
```

## 10

```python
    def _check_gluteal_contact(self, meshes, volumes):
        for side in ('.L', '.R'):
            key = 'gluteus' + side
            v, t = meshes[key]
            self.assertLess(abs(abs(_volume6(v, t))/(6*volumes[key])-1), 1e-6)
            for other in ('iliacus' + side, 'psoas_major' + side):
                for a, b in ((key, other), (other, key)):
                    points, faces = meshes[a]
                    partner, triangles = meshes[b]
                    shell = faces[(faces.min(1) > 0) & (faces.max(1) < len(points)-1)]
                    samples = np.vstack((points[1:-1], points[shell].mean(1)))
                    self.assertEqual(inside_count(samples, partner[triangles]), 0, (a, b))
```

## 11

```python
            shell = t[(t.min(1) > 0) & (t.max(1) < len(v)-1)]
            samples = np.vstack((v[1:-1], v[shell].mean(1)))
            for name, owner, rest, faces, _ in self.rig[1]:
                if name in ('hip_bone' + side, 'femur' + side, 'sacrum'):
                    m = frames[owner][index]
                    bone = rest @ m[:3, :3].T + m[:3, 3]
                    self.assertEqual(inside_count(samples, bone[faces]), 0, (key, name, index))
            for other in ('iliacus' + side, 'psoas_major' + side):
```

## 12

```python
    def test_gluteal_volume_preserves_attachment_rings(self):
        frames, _ = skeleton(self.j, np.zeros((1, 22, 3)), np.zeros((1, 3)))
        v, t = next((v, t) for key, v, t, _ in snapshot(self.exe, frames, 0, {})
                    if key == 'gluteus.L')
        target = abs(_volume6(v, t))/6
        compressed = v.copy()
        rings = compressed[1:-1].reshape(-1, 24, 3)[1:-1]
        rings += .1*(rings.mean(axis=1, keepdims=True) - rings)
        restored = _restore(compressed, t, 0, target, fixed_collars=True)
        np.testing.assert_array_equal(restored[:25], v[:25])
        np.testing.assert_array_equal(restored[-25:], v[-25:])
        self.assertLess(abs(abs(_volume6(restored, t))/(6*target)-1), 1e-6)
```

## 13

```python
            # Only the shared soft-tissue junction can slide. Both bony
            # anchors must stay fixed and the junction must never split.
            if name.startswith('tensor_fasciae_latae.'):
                np.testing.assert_array_equal(v[0], w[0])
            elif name.startswith('iliotibial_tract.'):
                np.testing.assert_array_equal(v[-1], w[-1])
                for parts, band in ((base, v), (active, w)):
                    tensor = next(q for k,q,_,_ in parts if k == 'tensor_fasciae_latae'+name[-2:])
                    np.testing.assert_array_equal(tensor[-1], band[0])
                self.assertLess(np.linalg.norm(v[0]-w[0]), .01)
            else:
                np.testing.assert_array_equal(v[[0,-1]],w[[0,-1]])
```

## 14

```python
    def test_iliotibial_series_work(self):
        h = 1e-4
        pose = np.zeros((6, 22, 3))
        pose[:, 1:3, 0] = -.35
        pose[:, 4:6, 0] = .82
        for group in (1, 4):
            i = 0 if group == 1 else 3
            pose[i:i+3, group:group+2, 0] += np.array([-h, 0, h])[:, None]
        strain, joint, muscle, arms = self.net.paths(self.j, pose, np.zeros((6, 3)), None)
        for side, hip in [('L', 1), ('R', 2)]:
            idx = self.net.names.index('tensor_fasciae_latae.'+side)
            for i in (0, 3):
                derivative = (strain[i+2, idx]-strain[i, idx])*self.net.length[idx]/(2*h)
                arm = arms[i+1, (joint == hip+i) & (muscle == idx), 0].sum()
                self.assertGreater(abs(arm), .001)
                self.assertAlmostEqual(arm, -derivative, places=7)
```

## 15

```python
            band, faces = meshes['iliotibial_tract'+side]
            centres = band[1:-1].reshape(-1, 24, 3).mean(axis=1)
            path = np.vstack((band[0], centres, band[-1]))
            delta = np.diff(path, axis=0)
            directions = delta/np.linalg.norm(delta, axis=1, keepdims=True)
            turns = np.sum(directions[1:]*directions[:-1], axis=1)
            self.assertGreater(turns.min(), np.cos(np.deg2rad(5)), (side, index))
            self.assertEqual(inside_count(thigh, band[faces]), 0, (side, index))
            # Include the insertion
```

## 16

```python
    def test_iliotibial_knee_excursion(self):
        # OpenSim Gait2392 subject01, neutral hip, knee_angle 0 to -120
        # degrees. Compare length change, independent of absolute stature.
        reference_mm = [0., 2.6, 4.7, 6.6, 8.6, 10.2, 11.6, 12.8,
                        13.8, 14.6, 15.2, 15.6, 15.9]
        pose = np.zeros((len(reference_mm), 22, 3))
        pose[:, 4:6, 0] = np.deg2rad(np.arange(0, 121, 10))[:, None]
        strain, _, _, _ = self.net.paths(self.j, pose, np.zeros((len(pose), 3)), None)
        for side in ('.L', '.R'):
            idx = self.net.names.index('tensor_fasciae_latae'+side)
            excursion = strain[:, idx]*self.net.length[idx]*1000
            self.assertAlmostEqual(excursion[0], 0., places=7)
            np.testing.assert_allclose(excursion, reference_mm, atol=1.2)
```

## 17

```python
        # Compare active strength at fixed geometry first. Only the subsequent
        # pressure correction is allowed to change the two sliding paths.
        paths = self.net.paths(self.j, self.p, self.t, None)
        _, before = geometric._recruit(paths, self.fps, demand, 1.)
        _, after = self.net._recruit(paths, self.fps, demand, 1.)
        for key in ('strain', 'shear_N'):
            np.testing.assert_array_equal(before[key], after[key])
        old, before = geometric.solve(*args)
        new, after = self.net.solve(*args)
        changed = np.any(before['strain'] != after['strain'], axis=0)
        self.assertEqual(set(np.flatnonzero(changed)), set(self.net.lateral))
        contact = after['predicted_contact_N']
        slide = after['lateral_slide_m']
        self.assertEqual(slide.shape, (len(self.p), 2))
        self.assertTrue((contact >= 0).all())
        self.assertGreater(contact.max(), 1.)
        self.assertLess(np.abs(slide).max(), .005)
        corrected = self.net.paths(self.j, self.p, self.t, None, slide)
        np.testing.assert_array_equal(corrected[0], after['strain'])
```

## 18

```python
            slide = network.state['lateral_slide_m'][frame]
            parts = snapshot(self.exe, frames, frame, activation, volumes, lateral_slide_m=slide)
            meshes = {n: (v, t) for n, v, t, _ in parts}
            for col, side in enumerate(('.L', '.R')):
                idx = network.names.index('tensor_fasciae_latae'+side)
                seam = network.lateral[idx][1].copy()
                seam[0] += (1-2*col)*slide[col]
                hip = frames['hip'+side][frame]
                anchor = meshes['iliotibial_tract'+side][0][0]
                np.testing.assert_allclose(anchor, hip[:3, :3] @ seam+hip[:3, 3], atol=1e-6)
```

## 19

```python
    def test_lateral_load_distribution(self):
        from tools.body.tissue_view import _fascial_load
        frames, _ = skeleton(self.j, np.zeros((1, 22, 3)), np.zeros((1, 3)))
        meshes = {key: (v, t) for key, v, t, _ in snapshot(self.exe, frames, 0, {})}
        for sign, side in ((1, '.L'), (-1, '.R')):
            thigh = meshes['vastus_lateralis'+side]
            band = meshes['iliotibial_tract'+side][0]
            v, t = thigh
            rest = v.copy()
            axis = sign*frames['hip'+side][0, :3, 0]
            _fascial_load(thigh, band, axis, 0., 1.)
            np.testing.assert_array_equal(v, rest)
            load = _fascial_load(thigh, band, axis, 100., 1.)
            self.assertTrue((load >= 0.).all())
            self.assertAlmostEqual(load.sum(), 100.)
            for collar in (slice(25), slice(-25, None)):
                np.testing.assert_array_equal(v[collar], rest[collar])
            self.assertLess(abs(_volume6(v, t)/_volume6(rest, t)-1), 1e-6)
            self.assertGreater(((rest-v) @ axis).max(), .0001)
            self.assertLess(np.linalg.norm(rest-v, axis=1).max(), .0021)

    def test_recruitment_and_reciprocity
```

## 20

```python
    def test_tract_compression_work(self):
        # Hold the junction fixed and perturb the mid-tract coordinate.
        # Virtual work must agree with the change of total fibre length.
        pose = np.zeros((3, 22, 3))
        pose[:, 4:6, 0] = .9
        h = 1e-6
        depth = np.full((3, 2), .0002) + np.array([-h, 0., h])[:, None]
        slide = np.zeros_like(depth)
        strain = self.net.paths(self.j, pose, np.zeros((3, 3)), None, slide, depth)[0]
        state = dict(strain=strain, activation=np.zeros_like(strain),
                     tension_N=np.full_like(strain, 100.))
        args = self.j, pose, state, 1., slide, depth
        _, _, relaxed, load = self.net._lateral_support(*args)
        for col, side in enumerate(('.L', '.R')):
            idx = self.net.names.index('tensor_fasciae_latae'+side)
            slope = (strain[0, idx]-strain[2, idx])*self.net.length[idx]/(2*h)
            self.assertAlmostEqual(load[1, col], 100.*slope, places=5)
            state['activation'][:, self.net.names.index('vastus_lateralis'+side)] = 1.
        _, _, active, fixed_load = self.net._lateral_support(*args)
        np.testing.assert_array_equal(load, fixed_load)
        self.assertTrue(np.all((active > 0.) & (active < relaxed)))
        state['tension_N'].fill(0.)
        _, _, unloaded, force = self.net._lateral_support(*args)
        self.assertFalse(unloaded.any() or force.any())

    def test_iliotibial_series_work(self):
```

## 21

```python
        self.assertGreater(depth.max(), 0.)
        for k, side in enumerate(('.L', '.R')):
            vastus = self.net.names.index('vastus_lateralis'+side)
            stiffness = 100.*(1.+after['activation'][:, vastus])
            limit = .0006*self.j['crown'][1]/1.75
            np.testing.assert_allclose(depth[:, k], limit*np.tanh(load[:, k]/stiffness),
                                       atol=1e-6, rtol=0.)
```

## 22

```python
    def test_lateral_surface_gap(self):
        # Crossing strips overlap without either triangle containing any
        # projected vertex of the other. The minimum lies on two edges.
        faces = np.array([[0, 1, 2]])
        a = np.array([[.002, -2, -.1], [.002, 2, -.1], [.002, 0, .1]])
        b = np.array([[0., -.1, -2], [0., -.1, 2], [0., .1, 0]])
        for sign in (1, -1):
            outer = a*[sign, 1., 1.]
            self.assertAlmostEqual(surface_gap((outer, faces), (b, faces), np.eye(3), sign), .002)
            outer[:, 0] -= sign*.003
            self.assertAlmostEqual(surface_gap((outer, faces), (b, faces), np.eye(3), sign), -.001)
        self.assertTrue(np.isinf(surface_gap((a, faces), (b+[0, 4, 0], faces), np.eye(3), 1)))
        self.assertAlmostEqual(surface_gap((a, faces), (a, faces), np.eye(3), 1), 0.)
        self.assertAlmostEqual(surface_gap((a*.25, faces), (a, faces), np.eye(3), 1), -.0015)

    def test_iliopsoas_neutral_mesh
```

## 23

```python
    def test_tract_surface_compression(self):
        from tools.body.tissue_view import _separate_tract
        frames, _ = skeleton(self.j, np.zeros((1, 22, 3)), np.zeros((1, 3)))
        meshes = {key: (v, t) for key, v, t, _ in snapshot(self.exe, frames, 0, {})}
        for sign, side in ((1, '.L'), (-1, '.R')):
            basis = frames['hip'+side][0, :3, :3]
            thigh = meshes['vastus_lateralis'+side]
            band = meshes['iliotibial_tract'+side]
            rest = thigh[0].copy()
            # Translate along the femoral lateral axis to reproduce the
            # 0.41 mm penetration observed near the end of the walking clip.
            gap = surface_gap(band, thigh, basis, sign)
            band[0][:] -= sign*(gap+.00041)*basis[:, 0]
            fixed = band[0].copy()
            self.assertAlmostEqual(surface_gap(band, thigh, basis, sign), -.00041)
            _separate_tract(band, thigh, basis, sign, 1.)
            self.assertGreater(surface_gap(band, thigh, basis, sign), .00009)
            np.testing.assert_array_equal(band[0], fixed)
            for collar in (slice(25), slice(-25, None)):
                np.testing.assert_array_equal(thigh[0][collar], rest[collar])
            self.assertLess(abs(_volume6(*thigh)/_volume6(rest, thigh[1])-1), 1e-6)

    def test_lateral_load_distribution(self):
```

## 24

```python
    def test_tract_contact_feedback(self):
        # Approximate left loading near the end of overground stance.
        # Keep the pose fixed to isolate contact-induced recruitment.
        pose = np.zeros((3, 22, 3))
        pose[:, 1] = [-.066, -.050, -.108]
        pose[:, 4] = [.245, -.062, -.017]
        demand = np.zeros_like(pose)
        demand[:, 1] = [-178., 11., 25.]
        demand[:, 4] = [-106., 4., 12.]
        args = self.j, pose, 30., np.zeros((3, 3)), None, demand
        baseline, old = self.net.solve(*args)
        network = Network(self.exe, thigh_contact=True)
        torque, state = network.solve(*args)
        deficit = state['tract_deficit_m']
        shift = state['tract_seam_shift_m']
        self.assertGreater(deficit[0, 0], 0.)
        self.assertTrue(np.all((shift >= 0.) & (shift <= .5*deficit)))
        self.assertGreater(shift[0, 0], 0.)
        self.assertGreater(np.linalg.norm(torque[:, 1]-baseline[:, 1]), 1e-6)
        self.assertLess(abs(state['lateral_residual_m']).max(), 1e-6)
        self.assertGreater(np.linalg.norm(state['tension_N']-old['tension_N']), 1e-6)
        from tools.body.tissue_view import tract_feedback
        frames, _ = skeleton(self.j, pose, args[3])
        remaining, _ = tract_feedback(self.exe, frames, network.names, state, self.j['crown'][1]/1.75)
        self.assertLess(remaining[0, 0], deficit[0, 0])

    def test_tract_surface_compression(self):
```

## 25

```python
    def test_stance_refinement_in_belt_frame(self):
        from tools.body.floor_contact import refine_stance, sole_motion

        fps, n = 60., 32
        pose = np.zeros((n, 22, 3))
        root = np.zeros((n, 3))
        root[:, 2] = -np.arange(n)/fps
        frames, _ = skeleton(self.j, pose, root)
        height, _ = sole_motion(self.rig[1], frames, fps)
        root[:, 1] -= height.min(axis=1)
        frames, xyz = skeleton(self.j, pose, root)
        aligned = refine_stance(self.rig[1], frames, xyz, pose, fps, 1.)
        np.testing.assert_allclose(aligned, pose, atol=1e-10)
        root[:, 0] = .006*np.sin(np.arange(n)*2*np.pi/n)
        frames, xyz = skeleton(self.j, pose, root)
        refined = refine_stance(self.rig[1], frames, xyz, pose, fps, 1.)
        moved, _ = skeleton(self.j, refined, root)
        for side in ('L', 'R'):
            key = 'ankle.'+side
            np.testing.assert_allclose(moved[key][:, :3, :3], frames[key][:, :3, :3], atol=1e-10)
        before = sole_motion(self.rig[1], frames, fps)[1][:, :, 0]
        after = sole_motion(self.rig[1], moved, fps)[1][:, :, 0]
        self.assertLess(np.linalg.norm(after), np.linalg.norm(before))

    def test_plantar_load_shift_is_not_slip(self):
```

## 26

```python
    def test_pelvis_support_through_heading_change(self):
        from tools.body.floor_contact import fit_pelvis_support, sole_motion
        from scipy.spatial.transform import Rotation

        n, fps = 41, 60.
        pose = np.zeros((n, 22, 3))
        pose[:, 0, 2] = .04*np.cos(np.linspace(0., np.pi, n))
        root = np.zeros((n, 3))
        root[:, 1] = .01*np.sin(np.linspace(0., 2*np.pi, n))
        base = Rotation.from_rotvec(pose[:, 0])
        for heading in (0., np.pi/2, np.pi):
            pose[:, 0] = (Rotation.from_euler('y', heading)*base).as_rotvec()
            frames, xyz = skeleton(self.j, pose, root)
            fitted, corrected = fit_pelvis_support(self.rig[1], frames, xyz, pose, root, fps, 0.)
            moved, _ = skeleton(self.j, fitted, corrected)
            for bone in ('lumbar', 'hip.L', 'hip.R', 'ankle.L', 'ankle.R'):
                np.testing.assert_allclose(moved[bone][:, :3, :3], frames[bone][:, :3, :3], atol=1e-10)
            np.testing.assert_array_equal(corrected[:, [0, 2]], root[:, [0, 2]])
            height, _ = sole_motion(self.rig[1], moved, fps)
            if heading == 0.:
                reference = height
                self.assertGreater(np.linalg.norm(fitted-pose), 0.)
            else:
                np.testing.assert_allclose(height, reference, atol=1e-8)

    def test_stance_refinement_in_belt_frame(self):
```

## 27

```python
self.assertLess(np.linalg.norm(velocity[:, :, [0, 2]], axis=2).mean(), .015)
        travel = velocity.cumsum(axis=0)/fps
        self.assertLess(np.ptp(travel[:, :, 2], axis=0).max(), .006)

    def test_double_stance_rejects_steps_and_large_motion(self):
        from tools.body.floor_contact import anchor_double_stance

        root = np.zeros((101, 3))
        height = np.zeros((101, 2))
        speed = np.zeros((100, 2, 3))
        speed[:, :, 2] = .04
        anchored = anchor_double_stance(height, speed, root, 100.)
        self.assertGreater(np.ptp(anchored[:, 2]), .035)
        np.testing.assert_allclose(anchored.mean(0), 0., atol=1e-12)
        height[50, 1] = .025
        np.testing.assert_array_equal(anchor_double_stance(height, speed, root, 100.), root)
        height[:] = 0.
        speed[50, 0, 2] = .3
        np.testing.assert_array_equal(anchor_double_stance(height, speed, root, 100.), root)
        speed[:, :, 2] = .12
        np.testing.assert_array_equal(anchor_double_stance(height, speed, root, 100.), root)
```
