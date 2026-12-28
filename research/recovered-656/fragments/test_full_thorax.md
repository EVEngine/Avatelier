# test_full_thorax.py 相关代码片段

按修改记录中的出现顺序提取多行字符串。包含替换前后的片段、试验版本和同次编辑的其他文件片段，未必都属于标题文件。保留缩进，不可直接拼接执行。

## 1

```python
            before = {}
            glide = tissue_view._axillary_glide

            def observe(items, *args):
                for n,v,_,_ in items:
                    if n.startswith('coracobrachialis.'):
                        before[n] = v.copy()
                glide(items, *args)

            with patch.object(tissue_view, '_axillary_glide', observe):
                meshes = {n:(v,t) for n,v,t,_ in snapshot(exe,frames,i,activation,volumes)}
```

## 2

```python
                name = 'coracobrachialis'+side
                belly, triangles = meshes[name]
                np.testing.assert_array_equal(belly[[0,-1]], before[name][[0,-1]])
                self.assertAlmostEqual(abs(_volume6(belly,triangles))/(6*volumes[name]), 1., places=5)
                fan_world = np.concatenate(fan) @ chest[:3,:3].T + chest[:3,3]
                current = crossing_count(fan_world, belly[triangles])
                original = crossing_count(fan_world, before[name][triangles])
                self.assertLessEqual(current, original, (frame,side))
                if frame == 45:
                    self.assertLess(current, .2*original, side)
                for neighbour in ('biceps_short', 'pectoralis_clavicular'):
                    points, faces = meshes[neighbour+side]
                    self.assertLessEqual(crossing_count(belly[triangles],points[faces]),
                                         crossing_count(before[name][triangles],points[faces]),
                                         (frame,side,neighbour))
```

## 3

```python
def max_turn_degrees(vertices):
    """Compare consecutive 3 mm chords independently of ring tessellation."""
    centres = vertices[1:-1].reshape(-1,24,3).mean(axis=1)
    line = np.vstack((vertices[0], centres, vertices[-1]))
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(line,axis=0),axis=1))]
    samples = np.arange(0., distance[-1], .0002)
    points = np.column_stack([np.interp(samples,distance,x) for x in line.T])
    tangent = points[15:]-points[:-15]
    tangent /= np.linalg.norm(tangent,axis=1,keepdims=True)
    cosine = np.sum(tangent[15:]*tangent[:-15],axis=1)
    return np.degrees(np.arccos(np.clip(cosine.min(),-1.,1.)))


class Thorax(unittest.TestCase):
```

## 4

```python
    def test_shared_attachment(self):
        face = np.array([[[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]]])
        other = np.array([[[0.,0.,0.],[.3,.1,1.],[.1,.3,1.]]])
        self.assertEqual(crossing_count(face,other), 1)
        self.assertEqual(crossing_count(face,other,face[0,0]), 0)
        other[0,2,2] = -1.
        self.assertEqual(crossing_count(face,other,face[0,0]), 1)

    @unittest.skipUnless(os.getenv
```

## 5

```python
def self_crossings(triangles):
    """Count unordered non-coplanar crossings, including across band seams."""
    low, high = triangles.min(1), triangles.max(1)
    mid = (low+high)/2
    radius = np.linalg.norm(high-mid,axis=1).max()
    i,j = cKDTree(mid).query_pairs(2*radius,output_type='ndarray').T
    keep = ((high[i]>=low[j]) & (high[j]>=low[i])).all(1)
    i,j = i[keep],j[keep]
    # Both neighbouring bands include the same closed boundary. Match
    # the repeated vertices before excluding faces sharing a vertex.
    _, ids = np.unique(triangles.reshape(-1,3), axis=0, return_inverse=True)
    ids = ids.reshape(-1,3)
    separate = (ids[i,:,None] != ids[j,None,:]).all((1,2))
    a,b = triangles[i[separate]], triangles[j[separate]]
    return np.count_nonzero(edge_hits(a,b) | edge_hits(b,a))


def max_turn_degrees(vertices):
```

## 6

```python
    def test_self_crossings(self):
        a = [[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]]
        adjacent = [[0.,0.,0.],[1.,0.,0.],[0.,0.,1.]]
        cut = [[.2,.2,-1.],[.2,.2,1.],[.6,.2,1.]]
        self.assertEqual(self_crossings(np.array([a,adjacent])), 0)
        self.assertEqual(self_crossings(np.array([a,adjacent,cut])), 1)

    def test_shared_attachment(self):
```

## 7

```python
    def check_latissimus(self, path, up):
        exe = Path('build/core/avatelier_motion')
        joints, _, _ = bind(subprocess.check_output([exe,'--bind-bones'], text=True))
        pose, _, root = load_clip(path,up)
        frames, _ = skeleton(joints,pose[:1],root[:1])
        meshes = snapshot(exe,frames,0,{})
        for side in ('.L','.R'):
            fan = np.concatenate([v[t] for name,v,t,_ in meshes
                                  if name.startswith('latissimus_') and name.endswith(side)])
            self.assertEqual(self_crossings(fan), 0, side)

    @unittest.skipUnless(os.getenv('AMASS_NPZ'), 'requires AMASS')
    def test_seated_fan(self):
        self.check_latissimus(os.environ['AMASS_NPZ'],'z')

    @unittest.skipUnless(os.getenv('GAIT_GRF'), 'requires OpenSim gait')
    def test_walking_fan(self):
        self.check_latissimus(os.environ['GAIT_GRF'],'y')

    @unittest.skipUnless(os.getenv('SQUAT_NPZ')
```

## 8

```python
            posterior = 'deltoid_posterior'+side
            p,q = meshes[posterior]
            self.assertAlmostEqual(_volume6(p,q)/(6*volumes[posterior]), 1., places=5)
            self.assertEqual(self_crossings(p[q]), 0, posterior)
            self.assertEqual(crossing_count(w[r], p[q]), 0, posterior)
            self.assertEqual(crossing_count(w[r], bone('humerus'+side)), 0, long_head)
```

## 9

```python
            shaft = bone('humerus'+side)
            points = shaft.reshape(-1,3)
            for label in ('anterior', 'lateral', 'posterior'):
                head = 'deltoid_'+label+side
                p,q = meshes[head]
                self.assertAlmostEqual(_volume6(p,q)/(6*volumes[head]), 1., places=5)
                self.assertEqual(self_crossings(p[q]), 0, head)
                # Snap serialization roundoff only at the shared insertion.
                pin = points[np.linalg.norm(points-p[-1],axis=1).argmin()]
                self.assertLess(np.linalg.norm(p[-1]-pin), 1e-6, head)
                surface = p.copy()
                surface[-1] = pin
                self.assertEqual(crossing_count(surface[q], shaft, pin), 0, head)
            p,q = meshes['deltoid_posterior'+side]
```

## 10

```python
        # At 120 Hz the posterior and lateral heads used to jump out
        # and back in a single sample (22 and 25 mm second differences).
        for centre in (281, 288):
            window = slice(centre-1, centre+2)
            frames, _ = skeleton(joints, pose[window], root[window])
            sequence = [{n:v for n,v,_,_ in snapshot(exe, frames, i, {}, volumes)}
                        for i in range(3)]
            for label in ('anterior', 'lateral', 'posterior'):
                head = 'deltoid_'+label+'.R'
                second = np.diff([frame[head] for frame in sequence], n=2, axis=0)
                self.assertLess(np.linalg.norm(second, axis=-1).max(), .012, (centre, head))
```

## 11

```python
    def check_long_head(self, clip, up, frame):
        exe = Path('build/core/avatelier_motion')
        joints, parts, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        volumes = bind_volumes(exe)
        pose, _, root = load_clip(clip, up)
        frames, _ = skeleton(joints, pose[frame:frame+1], root[frame:frame+1])
        meshes = {n:(v,t) for n,v,t,_ in snapshot(exe, frames, 0, {}, volumes)}
        for side in ('.L', '.R'):
            name = 'triceps_long'+side
            v,t = meshes[name]
            self.assertAlmostEqual(abs(_volume6(v,t))/(6*volumes[name]), 1., places=5)
            self.assertEqual(self_crossings(v[t]), 0, name)
            for bone in ('scapula', 'humerus'):
                key,p,q = next((k,x,y) for n,k,x,y,_ in parts if n == bone+side)
                transform = frames[key][0]
                obstacle = p[q] @ transform[:3,:3].T + transform[:3,3]
                self.assertEqual(crossing_count(v[t], obstacle), 0, (name, bone))
            for neighbour in ('teres_major', 'teres_minor', 'deltoid_posterior',
                              'triceps_medial', 'triceps_lateral'):
                p,q = meshes[neighbour+side]
                shared = v[-1] if neighbour.startswith('triceps_') else None
                self.assertEqual(crossing_count(v[t], p[q], shared), 0, (name, neighbour))

    @unittest.skipUnless(os.getenv('AMASS_NPZ'), 'requires AMASS')
    def test_seated_long_head(self):
        self.check_long_head(os.environ['AMASS_NPZ'], 'z', 200)

    @unittest.skipUnless(os.getenv('GAIT_GRF'), 'requires OpenSim gait')
    def test_walking_long_head(self):
        self.check_long_head(os.environ['GAIT_GRF'], 'y', 40)

    @unittest.skipUnless(os.getenv('SQUAT_NPZ'), 'requires OpenCap squat')
    def test_squat_long_head(self):
        self.check_long_head(os.environ['SQUAT_NPZ'], 'y', 96)
```

## 12

```python
                    for bone_name in ('humerus', 'scapula'):
                        key, p, q = next((a, x, f) for n, a, x, f, _ in parts if n == bone_name+side)
                        transform = frames[key][i]
                        bone = p[q] @ transform[:3, :3].T + transform[:3, 3]
                        self.assertEqual(crossing_count(v[t], bone), 0, bone_name)
                    for neighbour in ('triceps_long', 'teres_minor', 'deltoid_posterior'):
                        p, q = meshes[neighbour+side]
                        self.assertEqual(crossing_count(v[t], p[q]), 0, neighbour)
```

## 13

```python
    @unittest.skipUnless(os.getenv('SQUAT_NPZ'), 'requires OpenCap squat')
    def test_latissimus_neutral_transition(self):
        exe = Path('build/core/avatelier_motion')
        joints, _, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        volumes = bind_volumes(exe)
        pose, _, root = load_clip(os.environ['SQUAT_NPZ'], 'y')
        frames, _ = skeleton(joints, pose[645:648], root[645:648])
        samples = []
        for i in range(3):
            meshes = snapshot(exe, frames, i, {}, volumes)
            bands = {n: v for n, v, _, _ in meshes if n.startswith('latissimus_')}
            self.assertEqual(len(bands), 6)
            samples.append(np.concatenate([bands[n] for n in sorted(bands)]))
        # A near-neutral bend used to release both sheets abruptly here.
        delta = np.diff(np.array(samples)*1000., n=2, axis=0)
        self.assertLess(np.linalg.norm(delta, axis=-1).max(), 2.)  # mm/frame²
```

## 14

```python
    def test_abducted_latissimus_clearance(self):
        exe = Path('build/core/avatelier_motion')
        joints, parts, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        volumes = bind_volumes(exe)
        # Controller samples at shoulder height and overhead.
        pose = np.zeros((2,22,3))
        for k, sign in enumerate((-1,1)):
            pose[:,13+k,2] = sign*np.array([.21136509,.07466567])
            pose[:,16+k,2] = sign*np.array([-.21028823,-.94568969])
        blades = np.repeat([[.35617109],[.6447543]], 2, axis=1)
        frames, _ = skeleton(joints, pose, np.zeros((2,3)), blades)
        for i, angle in enumerate((90,140)):
            meshes = {n: v[t] for n, v, t, _ in snapshot(exe, frames, i, {}, volumes)}
            for side in ('.L','.R'):
                with self.subTest(angle=angle, side=side):
                    fan = np.concatenate([p for n,p in meshes.items()
                                          if n.startswith('latissimus_') and n.endswith(side)])
                    self.assertEqual(self_crossings(fan), 0)
                    self.assertEqual(crossing_count(fan, meshes['triceps_long'+side]), 0)
                    for n, key, v, t, _ in parts:
                        if n in ('scapula'+side, 'humerus'+side):
                            m = frames[key][i]
                            self.assertEqual(crossing_count(fan, v[t] @ m[:3,:3].T+m[:3,3]), 0, n)
```

## 15

```python
                    for n, key, v, t, _ in parts:
                        if n in ('scapula'+side, 'humerus'+side):
                            m = frames[key][i]
                            bone = v[t] @ m[:3,:3].T + m[:3,3]
                            self.assertEqual(crossing_count(fan, bone), 0, n)
                            self.assertEqual(crossing_count(meshes['teres_major'+side], bone), 0, n)

    def test_teres_elevation_continuity(self):
        exe = Path('build/core/avatelier_motion')
        joints, _, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        volumes = bind_volumes(exe)
        # Adjacent 60 Hz controller outputs around 125 and 139 degrees.
        # The radial solver used to switch sides of the shaft at these poses.
        for samples in (
            [( .12058005, -.72067660, .50423260),
             ( .11929898, -.72800001, .50632176),
             ( .11798823, -.73525883, .50842314)],
            [( .07843209, -.92231624, .62253451),
             ( .07713357, -.93005852, .63002023),
             ( .07588391, -.93786712, .63745009)],
        ):
            collar, arm, blade = np.array(samples).T
            pose = np.zeros((3,22,3))
            for k, sign in enumerate((-1,1)):
                pose[:,13+k,2] = sign*collar
                pose[:,16+k,2] = sign*arm
            frames, _ = skeleton(joints, pose, np.zeros((3,3)), np.repeat(blade[:,None], 2, axis=1))
            points = []
            for i in range(3):
                meshes = {n: v for n,v,_,_ in snapshot(exe, frames, i, {}, volumes)}
                points.append([meshes['teres_major'+side][-73:-1] for side in ('.L','.R')])
            delta = np.diff(np.array(points)*1000., n=2, axis=0)
            self.assertLess(np.linalg.norm(delta, axis=-1).max(), 1.)  # mm/frame²
```

## 16

```python
                    if angle <= 36:
                        belly, faces = meshes['coracobrachialis'+side]
                        # Distal contact remains near the insertion. Check both
                        # the overlap and the bend over 3 mm tendon chords.
                        self.assertLessEqual(crossing_count(fan, belly[faces]), 24)
                        self.assertLess(max_turn_degrees(belly), 10.)
                        self.assertEqual(self_crossings(belly[faces]), 0)
                        for neighbour in ('pectoralis_clavicular', 'pectoralis_sternal'):
                            points, triangles = meshes[neighbour+side]
                            self.assertEqual(crossing_count(belly[faces], points[triangles]), 0)
```

## 17

```python
    def test_missing_collar_preserves_both_arm_frames(self):
        pose = np.zeros((3, 22, 3))
        pose[:, 16] = [[0, 0, -np.pi/2], [.6, -.2, -1.1], [.1, .4, .3]]
        pose[:, 17] = pose[:, 16]*[1, -1, -1]
        inferred = infer_missing_clavicles(pose)
        self.assertAlmostEqual(inferred[0, 13, 2], -.45)
        self.assertAlmostEqual(inferred[0, 14, 2], .45)
        for i in range(2):
            combined = (Rotation.from_rotvec(inferred[:, 13+i]) *
                        Rotation.from_rotvec(inferred[:, 16+i]))
            original = Rotation.from_rotvec(pose[:, 16+i])
            np.testing.assert_allclose(combined.as_matrix(), original.as_matrix(), atol=1e-12)
        with self.assertRaises(ValueError):
            infer_missing_clavicles(inferred)
```

## 18

```python
    def test_rotated_arm_teres_clearance(self):
        # CMU 01_01 frame 2636 with inferred collars, reflected for the other arm.
        exe = Path('build/core/avatelier_motion')
        joints, parts, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        volumes = bind_volumes(exe)
        pose = np.zeros((1, 22, 3))
        pose[0, [13, 16, 18]] = [[0, 0, -.394192586], [.725680787, -.027412976, -1.167651994],
                                 [0, -1.120725697, .647051246]]
        pose[0, [14, 17, 19]] = pose[0, [13, 16, 18]]*[1, -1, -1]
        frames, _ = skeleton(joints, pose, np.zeros((1, 3)), np.full((1, 2), -.043769018))
        meshes = {k: v[t] for k, v, t, _ in snapshot(exe, frames, 0, {}, volumes)}
        for side in ('.L', '.R'):
            major = meshes['teres_major'+side]
            self.assertEqual(self_crossings(major), 0)
            for key in ('teres_minor', 'triceps_long'):
                self.assertEqual(crossing_count(major, meshes[key+side]), 0, key+side)
            for name, key, v, t, _ in parts:
                if name in ('scapula'+side, 'humerus'+side):
                    transform = frames[key][0]
                    bone = v[t] @ transform[:3, :3].T + transform[:3, 3]
                    self.assertEqual(crossing_count(bone, major), 0, name)
```

## 19

```python
        items = snapshot(exe, frames, 0, {}, volumes)
        meshes = {k: v[t] for k, v, t, _ in items}
        for side in ('.L', '.R'):
            name = 'coracobrachialis'+side
            belly, faces = next((v,t) for k,v,t,_ in items if k == name)
            fan = np.concatenate([g for k,g in meshes.items()
                                  if k.startswith('latissimus_') and k.endswith(side)])
            self.assertLessEqual(crossing_count(fan, meshes[name]), 20)
            self.assertLessEqual(crossing_count(meshes['biceps_short'+side], meshes[name]), 36)
            self.assertLessEqual(crossing_count(meshes['pectoralis_clavicular'+side], meshes[name]), 20)
            self.assertEqual(crossing_count(meshes['pectoralis_sternal'+side], meshes[name]), 0)
            self.assertEqual(self_crossings(meshes[name]), 0)
            self.assertLess(max_turn_degrees(belly), 10.)
            self.assertAlmostEqual(abs(_volume6(belly, faces))/(6*volumes[name]), 1., places=5)
```

## 20

```python
            self.assertLess(area, 150., refined)

        # The opposite shoulder crosses the long-head axis. Sliding in
        # the same direction here would increase the existing overlap.
        right = []
        for name, v, t, _ in items:
            if name.startswith('latissimus_') and name.endswith('.R'):
                v, t = tissue_view._round_latissimus(v, t, volumes[name])
                right.append(v[t])
        triceps = next(v[t] for k, v, t, _ in items if k == 'triceps_long.R')
        depth, _ = sampled_overlap(np.concatenate(right), triceps)
        self.assertLess(depth, 9.)
```

## 21

```python
            surface = np.concatenate([v[t] for v, t in fan])
            self.assertEqual(self_crossings(surface), 0, i)
            if i == 2:
                # The long head crosses between adjacent rows midway through the roll.
                triceps = next(v[t] for k, v, t, _ in items if k == 'triceps_long.R')
                depth, area = sampled_overlap(surface, triceps)
                self.assertLess(depth, 4.5)
                self.assertLess(area, 450.)
            samples.append
```

## 22

```python
    def test_latissimus_belly_glide(self):
        # Turn frame 294. Contact moves one row towards the muscle belly.
        exe = Path('build/core/avatelier_motion')
        joints, _, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        volumes = bind_volumes(exe)
        pose = np.zeros((1, 22, 3))
        pose[0, [0, 3, 6, 9, 14, 17, 19]] = [
            [.2182724, .8863013, -.2473371], [-.0259691, .2322000, .2880841],
            [-.2069948, .0629551, .0055837], [.0001427, -.0004209, -.0000027],
            [-.0003338, -.0002345, -.0103992], [-1.4100651, -.291081, 1.6489298],
            [1.0653694, .0319027, -.0583699]]
        frames, _ = skeleton(joints, pose, np.zeros((1, 3)), np.array([[.302485, .142203]]))
        items = snapshot(exe, frames, 0, {}, volumes)
        fan = []
        for name, v, t, _ in items:
            if name.startswith('latissimus_') and name.endswith('.R'):
                v, t = tissue_view._round_latissimus(v, t, volumes[name])
                fan.append(v[t])
        surface = np.concatenate(fan)
        self.assertEqual(self_crossings(surface), 0)
        triceps = next(v[t] for k, v, t, _ in items if k == 'triceps_long.R')
        depth, area = sampled_overlap(surface, triceps)
        self.assertLess(depth, 8.5)
        self.assertLess(area, 1500.)
```

## 23

```python
        a, t = meshes['pectoralis_sternal.R']
        b, u = meshes['pectoralis_costal.R']
        self.assertEqual(crossing_count(a[t], b[u]), 0)
        self.assertEqual(crossing_count(b[u], a[t]), 0)

    def test_pectoral_contact_at_rest(self):
        exe = Path('build/core/avatelier_motion')
        joints, _, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        volumes = bind_volumes(exe)
        frames, _ = skeleton(joints, np.zeros((1, 22, 3)), np.zeros((1, 3)), np.zeros((1, 2)))
        items = snapshot(exe, frames, 0, {}, volumes)
        meshes = {k: v[t] for k, v, t, _ in items if k.startswith('pectoralis_')}
        for side in ('.L', '.R'):
            a = meshes['pectoralis_sternal'+side]
            b = meshes['pectoralis_costal'+side]
            self.assertEqual(crossing_count(a, b), 0, side)
            self.assertEqual(crossing_count(b, a), 0, side)
```

## 24

```python
    def test_pectoral_origin_in_turn(self):
        # CMU turn 278. The first clavicular row folded into its end cap.
        exe = Path('build/core/avatelier_motion')
        joints, _, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        pose = np.zeros((1, 22, 3))
        pose[0, [0, 3, 6, 9, 14, 17, 19]] = [
            [.35856429, 1.48292009, -.19041287], [-.09119098, .12114547, -.06889732],
            [-.26954789, .03725990, .12569092], [-.00009405, -.00054221, .00056734],
            [-.00101488, -.00092308, -.00814073], [-1.19735509, .77223998, 1.37686695],
            [.61092543, .10796506, -.12553457]]
        frames, _ = skeleton(joints, pose, np.zeros((1, 3)), np.array([[.42445360, .25708525]]))
        self.assert_pectoral_fan(snapshot(exe, frames, 0, {}), '.R')
```

## 25

```python
        # At 276, spreading the glide into the fifth row folded the lateral rim.
        pose[1, [0, 3, 6, 9, 14, 17, 19]] = [
            [.37847220, 1.54501583, -.20066235], [-.12234899, .11443978, -.11426333],
            [-.25191397, .03559293, .10822211], [-.00002129, -.00045312, .00052349],
            [-.00088102, -.00064239, -.02003910], [-.93518713, 1.02267761, 1.13129109],
            [.22138051, .24410273, -.18856876]]
        blades = np.array([[.42445360, .25708525], [.44858802, .26344174]])
        frames, _ = skeleton(joints, pose, np.zeros((2, 3)), blades)
        for index, frame in enumerate((278, 276)):
            with self.subTest(frame=frame):
                self.assert_pectoral_fan(snapshot(exe, frames, index, {}), '.R')
```

## 26

```python
        # At 272 the loaded lateral edge folded after coracobrachialis glide.
        pose[2, [0, 3, 6, 9, 14, 17, 19]] = [
            [.41069655, 1.66401220, -.22180465], [-.16367614, .09899338, -.18006797],
            [-.25452801, .02986890, .10591891], [.00033455, -.00032480, .00033188],
            [-.00029656, -.00012947, -.00777654], [-.46791462, 1.30394669, .72549546],
            [-.24663938, .58761634, -.27785697]]
        blades = np.array([[.42445360, .25708525], [.44858802, .26344174], [.45055849, .24228486]])
        frames, _ = skeleton(joints, pose, np.zeros((3, 3)), blades)
        volumes = bind_volumes(exe)
        for index, frame in enumerate((278, 276, 272)):
            with self.subTest(frame=frame):
                items = snapshot(exe, frames, index, {}, volumes)
                self.assert_pectoral_fan(items, '.R')
                key = 'pectoralis_clavicular.R'
                v, t = next((v, t) for name, v, t, _ in items if name == key)
                self.assertAlmostEqual(abs(_volume6(v, t))/(6*volumes[key]), 1., places=5)
```

## 27

```python
        pose[1, [0, 3, 6, 9, 14, 17, 19]] = [
            [.20238253, .97737945, -.23334020], [.02280287, .23175383, .26657148],
            [-.23179142, .06355759, .01167452], [.00018127, -.00047772, .00005583],
            [-.00037033, -.00030899, -.02203058], [-1.56693081, -.33390481, 1.71341267],
            [1.15525665, .04593091, -.09364835]]
        blades = np.array([[.39237445, .23599993], [.30137298, .16680932]])
        frames, _ = skeleton(joints, pose, np.zeros((2, 3)), blades)
        volumes = bind_volumes(exe)
        groups = ('pectoralis_', 'latissimus_', 'deltoid_', 'biceps_')
        for index, limits in enumerate(((2.5, .5, .5, .5), (4.5, 2., 2.5, .5))):
            items = snapshot(exe, frames, index, {}, volumes)
            key = 'coracobrachialis.R'
            v, t = next((v, t) for name, v, t, _ in items if name == key)
            self.assertEqual(self_crossings(v[t]), 0)
            self.assertAlmostEqual(abs(_volume6(v, t))/(6*volumes[key]), 1., places=5)
            self.assertLess(max_turn_degrees(v), 16.)
            for group, limit in zip(groups, limits):
                with self.subTest(frame=(280, 292)[index], group=group):
                    other = np.concatenate([a[f] for k, a, f, _ in items
                                            if k.startswith(group) and k.endswith('.R')])
                    self.assertLess(sampled_overlap(other, v[t])[0], limit)
```

## 28

```python
        # Keep the proximal tendon outside the anterior deltoid in both
        # directions. Testing only deltoid face centres misses a buried tip.
        belly, tri = meshes['coracobrachialis.R']
        head, faces = meshes['deltoid_anterior.R']
        self.assertLess(sampled_overlap(belly[tri], head[faces])[0], .5)
        self.assertLess(sampled_overlap(head[faces], belly[tri])[0], .5)
        self.assertEqual(self_crossings(head[faces]), 0)
        self.assertAlmostEqual(abs(_volume6(head, faces))/(6*volumes['deltoid_anterior.R']), 1., places=5)
        surface = np.concatenate(fan)
        for key, limit in [('pectoralis_sternal.R'
```

## 29

```python
    # A closed, consistently wound mesh may still pass through itself.
    # Never report an overlap for a group with an invalid member.
    invalid = {}
    for key, (vertices, faces) in meshes.items():
        if key.endswith(side) and key.startswith(('coracobrachialis.', 'deltoid_', 'latissimus_',
                                                  'pectoralis_', 'biceps_')):
            count = self_crossings(vertices[faces])
            if count:
                invalid[key] = int(count)
    if invalid and not diagnostics:
        raise ValueError(f'Self-intersecting surfaces: {invalid}')
    for source, targets in groups:
```

## 30

```python
            field = f'{source}_{prefix.rstrip("_")}_mm3'
            if source+side in invalid or any(k in invalid for k in keys):
                result[field] = None
                continue
            a = solid(source+side)
            total = 0.
```
