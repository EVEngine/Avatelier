# tissue_view.py 相关代码片段

按修改记录中的出现顺序提取多行字符串。包含替换前后的片段、试验版本和同次编辑的其他文件片段，未必都属于标题文件。保留缩进，不可直接拼接执行。

## 1

```python
def bind_volumes(exe):
    rows = subprocess.check_output([exe, '--bind-fibres'], text=True).splitlines()
    return {row.split()[0]: float(row.split()[-1]) for row in rows}


def snapshot(
```

## 2

```python
# The serratus slips slide with the scapula. Leave space for
        # sheet thickness and the chord between adjacent guide stations.
        reach = max((np.max((v-chest[:3,3]) @ chest[:3,0] * sign)
                     for name,v,_,_ in parts
                     if name.startswith('serratus_anterior_') and name.endswith(side)),
                    default=0.)
        lateral = max(.161, reach + .017)

        def arc(t, angles, radius=.161):
```

## 3

```python
    def test_arm_loft(self):
        # Unevenly spaced sections mimic the narrow distal taper.
        t = np.array([.07, .29, .57, .70, .91, .99])
        line = np.column_stack((.01*np.sin(np.pi*t), .15*t, .004*t**2))
        theta = np.arange(24)*np.pi/12
        rim = np.column_stack((.008*np.cos(theta), np.zeros(24), -.006*np.sin(theta)))
        rings = line[:,None] + np.sin(np.pi*t)[:,None,None]*rim
        v = np.vstack((np.zeros(3), rings.reshape(-1,3), [0., .15, .004]))
        volume = .5*np.pi*.008*.006*.15
        refined, faces = tissue_view._refine_arm_loft(v, volume)
        np.testing.assert_array_equal(refined[[0,-1]], v[[0,-1]])
        self.assertAlmostEqual(_volume6(refined,faces)/(6*volume), 1., places=6)
        edges = np.concatenate([faces[:, [j,(j+1)%3]] for j in range(3)])
        pairs, counts = np.unique(edges, axis=0, return_counts=True)
        self.assertTrue((counts == 1).all())
        np.testing.assert_array_equal(pairs, np.unique(edges[:,::-1], axis=0))
        # Interpolation should give the same surface in any rigid frame.
        from scipy.spatial.transform import Rotation
        rotation = Rotation.from_rotvec([.4, -.6, 1.2]).as_matrix()
        other, topology = tissue_view._refine_arm_loft(v @ rotation + 1., volume)
        np.testing.assert_array_equal(topology, faces)
        np.testing.assert_allclose(other, refined @ rotation + 1., atol=1e-10, rtol=0)

    def test_crossing(self):
```

## 4

```python
                    self.assertLess(current, .2*original, side)
                    centres = belly[1:-1].reshape(-1,24,3).mean(axis=1)
                    tangent = np.diff(np.vstack((belly[0],centres,belly[-1])),axis=0)
                    tangent /= np.linalg.norm(tangent,axis=1,keepdims=True)
                    self.assertGreater((tangent[1:]*tangent[:-1]).sum(1).min(),
                                       np.cos(np.deg2rad(10)), side)
```

## 5

```python
        # The teres major origin follows the inferior scapular angle.
        # Lower the upper border of the fan before turning around it.
        anchor = (lookup['teres_major'+side][1][0]-chest[:3,3]) @ chest[:3,:3]
        medial = np.clip(1-u/1.5, 0., 1.)
        drop = np.clip(guides[2][0,1]-anchor[1]+.022, 0., .075)
        guides[1][:,1] -= 2*first*drop*medial
        guides[2][:,1] -= drop*medial
        guides[2][:,0] += sign*.024*medial
        # When the insertion approaches the blade, turn laterally to
        # clear the distal scapular edge on the way to the humerus.
        close = smooth((.074-sign*(mid[-1,0,0]-anchor[0]))/.034)
        guides[3][:,0] += sign*.018*close*medial
        guides[3][:,2] += (.018+.006*close)*medial
        path = PchipInterpolator([0,first
```

## 6

```python
        # In a narrow axilla the last quarter passes beside the blade.
        # The excursion and its derivative vanish at both ends.
        upper = np.clip(4*np.linspace(0,1,rows)-3, 0., 1.)
        outward = .018*smooth((.041-clearance)/.022)
        centre[:,:,0] += sign*weight*outward*(16*upper**2*(1-upper)**2)[:,None]*medial
        normal = sign*np.cross
```

## 7

```python
        # With the arm down the costal border doubles back towards
        # the chest before the humeral insertion. Flatten its lateral
        # tangent while the insertion lies behind this guide. The
        # quadratic taper leaves the shared iliac seam fixed.
        costal = np.maximum(u-2., 0.)
        setback = guides[3][-1,2]-mid[-1,-1,2]
        spread = smooth(setback/.055)
        guides[3][:,0] += sign*.025*spread*costal**2
        path = PchipInterpolator([0,first
```

## 8

```python
        # In seated flexion the first row may pass behind the fixed
        # costal edge. Derive the forward tangent from the orientation
        # of that edge and its thickness, then fan the correction across
        # the neighbouring iliac band without separating the seam.
        edge = centre[0,-1]-centre[0,-2]
        tangent = sign*np.cross(edge, sheet[0,0,-1]-sheet[1,0,-1])
        tangent /= max(np.linalg.norm(tangent), 1e-12)
        advance = (centre[1,-1]-centre[0,-1]) @ tangent
        lift = max(.003-advance, 0.)*smooth((.001-advance)/.002)
        t = np.clip(np.arange(rows)/7., 0., 1.)
        decay = t*(1-t)**2
        centre += (weight*lift*decay/decay[1])[:,None,None]*smooth(u-1.)[None,:,None]*tangent
        normal = sign*np.cross
```

## 9

```python
        # When the insertion approaches the inferior angle in the
        # coronal plane, wrap outside serratus and below the blade.
        # Ease the descent for a narrow axilla to avoid a medial fold.
        span = np.hypot(clearance, mid[-1,0,1]-anchor[1])
        wrap = smooth((.138-span)/.022)
        guides[3][:,0] += sign*.025*wrap
        descent = .024*wrap*(1-.12*close)*medial
        guides[2][:,1] -= descent
        guides[3][:,1] -= descent
        path = Pchip
```

## 10

```python
            self.assertEqual(self_crossings(fan), 0, side)
            slips = np.concatenate([v[t] for name,v,t,_ in meshes
                                    if name.startswith('serratus_anterior_') and name.endswith(side)])
            self.assertEqual(crossing_count(fan, slips), 0, side)
            blade, faces = next((p,g) for n,_,p,g,_ in parts if n=='scapula'+side)
            transform = frames['scapula'+side][0]
            blade_world = blade[faces] @ transform[:3,:3].T + transform[:3,3]
            self.assertEqual(crossing_count(fan, blade_world), 0, side)
```

## 11

```python
    # The two bellies run alongside one another below the scapular spine.
    # Measure overlap along the inferolateral escape direction. Corresponding
    # sections use rings 2..6 of the ten-ring major and 0..4 of the six-ring minor.
    direction = .55*sign*chest[:3,0] - chest[:3,1]
    neighbour = minor[1:-1].reshape(-1,24,3)[:5]
    overlap = (neighbour@direction).max(1) - (rings[2:7]@direction).min(1)
    travel = np.clip(overlap.max()/(direction@direction)+.0015, 0., .019)
    taper = np.array([0., .1, .58, .92, 1., .94, .58, .16, 0., 0.])
    rings += strength*travel*taper[:,None,None]*direction

    # Blend nearby samples of the latissimus
```

## 12

```python
        mm = span / 238.5  # reference iliac origin spacing in mm
        plane = origin @ lateral - 42*mm
        forward, up = pelvis[:3, 2], pelvis[:3, 1]
        reach = -frames['hip' + side][index, :3, 1] @ forward
        u = np.clip((reach - .55)/.35, 0., 1.)
        flex = u*u*(3 - 2*u)
```

## 13

```python
                v[:] = _restore(v, faces, 0, volume)

            # The chords between rings can still cut through bone even
            # when both end sections are clear. Template offsets in mm.
            if base == 'psoas_major':
                # Continue around the anterior socket towards the medial
                # femoral insertion, retaining the terminal tendon ring.
                rings[2] += 3*mm*forward
                rings[3:5] += 9*mm*forward
                rings[4] -= 5*mm*lateral
            else:
                rings[4] -= mm*lateral
                rings[5] -= 2*mm*lateral
                # Deep flexion narrows the channel inside the iliac wing.
                # Compress towards the medial surface, then recover volume
                # across the whole belly. Leave both attachment poles fixed.
                for ring in rings[1:3]:
                    width = (ring-ring.mean(axis=0)) @ lateral
                    ring -= .4*flex*(width + 16*mm)[:, None]*lateral
                rings[3] += flex*mm*(3*lateral + 4*up)
                rings[4] += flex*mm*(4*up - 3*forward)
            v[:] = _restore(v, faces, 0, volume)


def _thoracic_glide
```

## 14

```python
            lateral = 'vastus_lateralis' + side
            thigh, surface = meshes[lateral]
            self.assertLess(abs(abs(_volume6(thigh, surface))/(6*volumes[lateral])-1), 1e-6)
            # Include the insertion and cap centroids at this interface.
            for points, faces, target in ((v, t, thigh[surface]), (thigh, surface, v[t])):
                self.assertEqual(inside_count(np.vstack((points, points[faces].mean(1))),
                                              target), 0, (key, lateral, index))
            for other in ('iliacus' + side
```

## 15

```python
        # Both attachments used for scale are fixed on the femur. The
        # reference span is 41.308 mm, independent of knee flexion.
        mm = np.linalg.norm(thigh[0] - glute[-1])/41.308
        lateral = basis[:, 0] if side == '.L' else -basis[:, 0]
        # Lateral shaft clearance tapers into the anterior patellar path.
        offsets = np.array([[8, 0], [20, 1], [32, 4], [30, 9], [16, 12], [2, 4]])
        rings += mm*(offsets @ np.stack((lateral, basis[:, 2])))[:, None]
        thigh[:] = _restore(thigh, faces, 0, volume)
```

## 16

```python
            femur = 'femur' + side
            owner, rest, faces = next((h, p, f) for n, h, p, f, _ in self.rig[1] if n == femur)
            m = frames[owner][index]
            bone = rest @ m[:3, :3].T + m[:3, 3]
            belly = np.vstack((thigh[1:-1], thigh[surface].mean(1)))
            self.assertEqual(inside_count(belly, bone[faces]), 0, (lateral, index))
            # Include the insertion
```

## 17

```python
def patella_frame(hip, axis, rotation, roll):
    """Half-angle rotation and posterior glide about the condylar axis."""
    cap = pivot(hip, axis, R.from_rotvec(.5*rotation).as_matrix())
    cap[:, :3, 3] -= cap[:, :3, 2] * (.012*roll[:, None])
    return cap


def vastus_offsets(side, span):
    """Femur-local offsets in metres for the six lateral vastus stations."""
    sign = 1 if side == '.L' else -1
    # Reference distance between the two femoral attachments is 41.308 mm.
    return np.array([[8, 0, 0], [20, 0, 1], [32, 0, 4], [30, 0, 9],
                     [16, 0, 12], [2, 0, 4]]) * [sign, 1, 1] * (span / 41.308)
```

## 18

```python
from scipy.interpolate import CubicSpline, PchipInterpolator

if __package__:
    from .full_body import vastus_offsets
else:
    from full_body import vastus_offsets
```

## 19

```python
def vastus_length(chord, offsets):
    # Linear interpolation along the chord plus the displayed shaft clearance.
    du = np.diff([0., .04, .20, .43, .63, .83, .97, 1.])
    steps = np.diff(np.pad(offsets, ((1, 1), (0, 0))), axis=0)
    return np.linalg.norm(chord[..., None, :] * du[:, None] + steps, axis=-1).sum(-1)


def vastus_arm(hip, knee, rotation, scale, origin, insertion, offsets):
    """Negative length gradient for spatial knee rotations in world axes."""
    # Perturb in the parent frame so coupled rotations and patellar glide
    # contribute to virtual work, including the half-angle transmission.
    h = 1e-5
    delta = R.from_rotvec(h*np.vstack((np.eye(3), -np.eye(3))))
    perturbed = (delta.as_matrix()[:, None] @ R.from_rotvec(rotation).as_matrix())
    angles = R.from_matrix(perturbed.reshape(-1, 3, 3)).as_rotvec()
    axis = knee + scale*np.array([0., .020, -.006])
    roll = scale*np.clip(angles[:, 0]/np.deg2rad(120), 0, 1)**2
    local = np.broadcast_to(np.eye(4), (len(angles), 4, 4))
    tip = apply(patella_frame(local, axis, angles, roll), insertion)
    lengths = vastus_length(tip-origin, offsets).reshape(6, -1)
    gradient = (lengths[:3]-lengths[3:]).T/(2*h)
    return -np.einsum('nij,nj->ni', hip[:, :3, :3], gradient)
```

## 20

```python
            if base == 'vastus_lateralis':
                span = np.linalg.norm(x-table['gluteus'+tag][4])
                offsets = self.vastus[i] = vastus_offsets(tag, span)
                lengths[-1] = vastus_length(y-x, offsets)
                centres[-1] += offsets.mean(axis=0)
            if base in tendons:
```

## 21

```python
            if i in self.vastus:
                hip = frames[a]
                knee = owner(b)
                offsets = self.vastus[i]
                chord = np.einsum('nji,nj->ni', hip[:, :3, :3], end-start)
                extension[:, i] = vastus_length(chord, offsets)-self.length[i]
                indices.append(knee)
                fibres.append(i)
                arms.append(vastus_arm(hip, joints[BODY[knee]], pose[:, knee],
                                       joints['crown'][1]/1.75, x, y, offsets))
                continue
            length = np.linalg.norm(end-start, axis=1)
```

## 22

```python
def lateral_guides(side, span):
    """Femoral offsets for the tensor and its iliotibial continuation."""
    mm = span / 70.
    axes = mm*np.array([[1 if side == '.L' else -1, 0, 0], [0, 0, 1]])
    tensor = np.array([[6, 5], [9, 9], [6, 13], [5, 15], [4, 9], [1, 2]])
    tract = np.array([[8, 0], [48, 5], [7, 0]])
    return ((np.array([.04, .20, .43, .63, .83, .97]), tensor @ axes),
            (np.array([.04, .50, .96]), tract @ axes))
```

## 23

```python
        tensor = muscles.get('tensor_fasciae_latae'+side)
        tract = muscles.get('iliotibial_tract'+side)
        if tensor and tract and len(tensor[0]) == 146 and len(tract[0]) == 74:
            _iliotibial_glide(tensor, tract, thigh, basis, side)


def _iliotibial_glide(tensor, tract, thigh, basis, side):
    """Slide the shared junction over the activated proximal vastus."""
    from scipy.spatial.transform import Rotation

    join = tensor[0][-1].copy()
    span = np.linalg.norm(join-thigh[0])
    lateral = basis[:, 0] if side == '.L' else -basis[:, 0]
    support = ((thigh[25:49]-join) @ lateral).max()
    seam = join + (support+10*span/70)*lateral + 8*span/70*basis[:, 2]
    guides = lateral_guides(side, span)
    for (v, faces), (stations, offsets) in zip((tensor, tract), guides):
        volume = abs(_volume6(v, faces))/6
        rings = v[1:-1].reshape(-1, 24, 3)
        radial = rings-rings.mean(axis=1, keepdims=True)
        if v is tensor[0]:
            v[-1] = seam
        else:
            v[0] = seam
            # The broad face of the band follows the lateral thigh.
            radial = radial @ Rotation.from_rotvec(basis[:, 1]*np.pi/2).as_matrix().T
        centres = v[0]+stations[:, None]*(v[-1]-v[0])+offsets @ basis.T
        rings[:] = centres[:, None]+radial
        v[:] = _restore(v, faces, 0, volume)
```

## 24

```python
    # Interpolate in femoral coordinates to preserve rigid-motion equivariance.
    # The smooth arc needs less lateral clearance than the three-ring chord.
    from scipy.interpolate import CubicSpline
    stations = np.linspace(0., 1., 25)[1:-1]
    controls = np.array([[0, 0], [6, 0], [36, 3.75], [5.25, 0], [0, 0]])
    tract = CubicSpline([0., .04, .5, .96, 1.], controls, bc_type='natural')(stations)
```

## 25

```python
        if v is tract[0]:
            # Interpolate the original width and thickness with a stable
            # vertex correspondence on all poses. Preserve the two poles.
            profile = CubicSpline([.04, .5, .96], radial, bc_type='natural')(stations)
            points = (centres[:, None]+profile).reshape(-1, 3)
            return _closed_loft(np.vstack((v[0], points, v[-1])), volume)
        rings[:] = centres[:, None]+radial
        v[:] = _restore(v, faces, 0, volume)
```

## 26

```python
    # The lateral condylar guide stays on the femur as the tibia rolls.
    # Fit its sagittal position to Gait2392 TFL excursion at 0..120 deg.
    from scipy.interpolate import CubicSpline
    knots = np.array([0., .04, .50, .76, .88, 1.])
    controls = np.array([[0, 0], [6, 0], [36, 3.75], [22, 2], [17, 4], [0, 0]]) @ axes
    controls[-2, 1] = 40.7*mm
    stations = np.linspace(0., 1., 97)
    weights = CubicSpline(knots, np.eye(len(knots)), bc_type='natural')(stations)
    return ((np.array([.04, .20, .43, .63, .83, .97]), tensor @ axes),
            (knots, controls, weights))


def tract_path(seam, tip, end, guide):
    """Femur-local spline with a fixed lateral guide and moving tibial tip."""
    knots, offsets, weights = guide
    points = seam + knots[:, None]*(tip-seam) + offsets
    points[-2] = tip + offsets[-2]
    return weights @ points + weights[:, -1, None]*(end[..., None, :]-tip)
```

## 27

```python
def tract_length(seam, tip, end, guide):
    path = tract_path(seam, tip, end, guide)
    return np.linalg.norm(np.diff(path, axis=-2), axis=-1).sum(-1)


def lateral_lengths(
```

## 28

```python
            # Recover the tibial anchor in bind coordinates, independently
            # of the current flexion. Express both ends in the femur frame.
            shin = frames['knee'+side][index]
            tip = (tract[0][-1]-shin[:3, 3]) @ shin[:3, :3]
            hip = frames['hip'+side][index]
            vertices, triangles = _iliotibial_glide(tensor, tract, thigh, hip, side, tip)
```

## 29

```python
def _iliotibial_glide(tensor, tract, thigh, hip, side, tip):
    """Slide the shared junction over the activated proximal vastus."""
    from scipy.spatial.transform import Rotation

    basis = hip[:3, :3]
    v, faces = tensor
    join = v[-1].copy()
    span = np.linalg.norm(join-thigh[0])
    lateral = basis[:, 0] if side == '.L' else -basis[:, 0]
    support = ((thigh[25:49]-join) @ lateral).max()
    seam = join + (support+10*span/70)*lateral + 8*span/70*basis[:, 2]
    (stations, offsets), guide = lateral_guides(side, span)
    volume = abs(_volume6(v, faces))/6
    rings = v[1:-1].reshape(-1, 24, 3)
    v[-1] = seam
    centres = v[0]+stations[:, None]*(seam-v[0])+offsets @ basis.T
    rings += centres[:, None]-rings.mean(axis=1, keepdims=True)
    v[:] = _restore(v, faces, 0, volume)

    v, faces = tract
    volume = abs(_volume6(v, faces))/6
    start, end = (np.stack((seam, v[-1]))-hip[:3, 3]) @ basis
    path = tract_path(start, tip, end, guide) @ basis.T + hip[:3, 3]
    rings = v[1:-1].reshape(-1, 24, 3)
    radial = rings-rings.mean(axis=1, keepdims=True)
    radial = radial @ Rotation.from_rotvec(basis[:, 1]*np.pi/2).as_matrix().T
    stations = np.linspace(0., 1., len(path))[1:-1]
    profile = CubicSpline([.04, .5, .96], radial, bc_type='natural')(stations)
    points = (path[1:-1, None]+profile).reshape(-1, 3)
    return _closed_loft(np.vstack((seam, points, v[-1])), volume)
```

## 30

```python
                    np.testing.assert_array_equal(tensor[-1], band[0])
                    np.testing.assert_array_equal(tensor[-25:-1], np.roll(band[1:25], -6, axis=0))
                    rim = band[1:25]-band[0]
                    area = np.cross(rim, np.roll(rim, -1, axis=0)).sum(axis=0)/2
                    self.assertGreater(np.linalg.norm(area), 1e-6)
                    self.assertTrue(np.all((tensor[-49:-25]-band[0]) @ area < 0))
                    self.assertTrue(np.all((band[25:49]-band[0]) @ area > 0))
```

## 31

```python
            band = _iliotibial_glide(tensor, tract, thigh, hip, side, tip)
            belly, band = _smooth_iliotibial_join(tensor, band)
            for pos, (name, _, _, color) in enumerate(parts):
                if name == 'iliotibial_tract'+side:
                    parts[pos] = (name, *band, color)
                elif name == 'tensor_fasciae_latae'+side:
                    parts[pos] = (name, *belly, color)
```

## 32

```python
            muscle = meshes['tensor_fasciae_latae'+side][0]
            rim = band[1:25]
            np.testing.assert_array_equal(rim, np.roll(muscle[-25:-1], 6, axis=0))
            edge = np.roll(rim, -1, axis=0)-rim
            # Normals of the two exterior triangles incident to each rim edge.
            left = np.cross(edge, rim-np.roll(muscle[-49:-25], 6, axis=0))
            right = np.cross(edge, np.roll(band[25:49]-rim, -1, axis=0))
            scale = np.linalg.norm(left, axis=1)*np.linalg.norm(right, axis=1)
            self.assertTrue(np.all(scale > 0.))
            cosine = (left*right).sum(axis=1)/scale
            self.assertGreater(cosine.min(), np.cos(np.deg2rad(10)), (side, index))
            centres = band[1:-1].reshape(-1, 24, 3).mean(axis=1)
```

## 33

```python
            belly, band = _smooth_iliotibial_join(tensor, band)
            if lateral_contact_N is not None:
                outward = basis[:, 0] * (1 if side == '.L' else -1)
                scale = np.linalg.norm(thigh[0] - glute[-1]) / .041308
                _fascial_load((thigh, faces), band[0], outward,
                              lateral_contact_N[int(side == '.R')], scale)
```

## 34

```python
        depth = after['tract_compression_m']
        target, force, indentation, load = self.net._lateral_support(self.j, self.p, after, 1., slide, depth)
        np.testing.assert_allclose(load, after['tract_load_N'])
        np.testing.assert_allclose(indentation-depth, after['tract_residual_m'])
        self.assertLess(np.max(np.abs(indentation-depth)), 1e-6)
        self.assertTrue(np.all(depth >= 0.))
        self.assertGreater(depth.max(), .0001)
```

## 35

```python
    # Only pairs closer than cutoff can activate a unilateral constraint.
    outer_mask = lo[:, 0] < high[:, 0].max()+cutoff
    inner_mask = high[:, 0] > lo[:, 0].min()-cutoff
    a, lo, hi = a[outer_mask], lo[outer_mask], hi[outer_mask]
    b, low, high = b[inner_mask], low[inner_mask], high[inner_mask]
    # Discard faces
```

## 36

```python
def _separate_tract(band, thigh, basis, sign, scale):
    """Resolve residual surface overlap after the reduced pressure solve."""
    from scipy.spatial import cKDTree

    margin = .0001*scale
    gap = surface_gap(band, thigh, basis, sign, cutoff=margin)
    if gap >= margin:
        return
    vertices, faces = thigh
    volume = abs(_volume6(vertices, faces))/6
    rings = vertices[1:-1].reshape(-1, 24, 3)
    outward = sign*basis[:, 0]
    # Spread compression over the adjacent wall. Keep both collars fixed
    # and recheck the constraint after each volume recovery.
    distance = cKDTree(band[0]).query(rings)[0]
    patch = np.exp(-.5*(distance/(.035*scale))**2)
    patch[[0, -1]] = 0.
    for _ in range(6):
        rings -= (margin-gap)*patch[:, :, None]*outward
        vertices[:] = _restore(vertices, faces, 0, volume, fixed_collars=True)
        gap = surface_gap(band, thigh, basis, sign, cutoff=margin)
        if gap >= margin-1e-6*scale:
            break
```

## 37

```python
    return parts


def tract_feedback(exe, frames, names, state, scale):
    """Share measured pre-projection overlap between wall and sliding seam."""
    volumes = bind_volumes(exe)
    slide = state['lateral_slide_m']
    deficit = np.zeros_like(slide)
    shift = np.zeros_like(slide)
    with subprocess.Popen([str(exe), '--thigh-frames'], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, text=True) as process:
        for i, position in enumerate(slide):
            process.stdin.write(_frame_input(frames, i))
            process.stdin.flush()
            lines = []
            for line in process.stdout:
                if line == '# end frame\n':
                    break
                lines.append(line)
            else:
                raise RuntimeError(f'Incomplete thigh geometry at frame {i}')
            activation = dict(zip(names, state['activation'][i]))
            raw = _decode_tissues(''.join(lines), activation, volumes)
            _gluteal_glide(raw, frames, i)

            def measure(displacement):
                parts = [(key, v.copy(), t, color) for key, v, t, color in raw]
                result = np.zeros(2)
                _lateral_thigh_contact(parts, frames, i, displacement, state['tract_load_N'][i],
                                       state['tract_compression_m'][i], deficit=result)
                return result

            deficit[i] = measure(position)
            if deficit[i].any():
                # An inward probe keeps the active contacts closed. For
                # equal compliance, minimize x^2+y^2 subject to slope*x+y
                # closing the deficit, where y is local wall compression.
                h = .0001*scale
                slope = np.maximum(0., (measure(position-h)-deficit[i])/h)
                shift[i] = deficit[i]*slope/(1.+slope*slope)
        process.stdin.close()
        if process.wait():
            raise RuntimeError('Thigh geometry stream failed')
    return deficit, shift
```

## 38

```python
            sign = 1 if side == '.L' else -1
            if deficit is None:
                _separate_tract(band, (thigh, faces), basis, sign, scale)
            else:
                margin = .0001*scale
                gap = surface_gap(band, (thigh, faces), basis, sign, cutoff=margin)
                deficit[int(side == '.R')] = max(0., margin-gap)
```

## 39

```python
def achilles_guides(side, heel, scale):
    """Shank guide, posterior heel guide and calcaneal insertion in bind space."""
    # Offsets from the original heel anchor, in mm. Terminate on the
    # posterior tuberosity, with room for the tendon above the insertion.
    sign = 1 if side == '.L' else -1
    return heel+scale*.001*np.array([[-sign, 129., -8.],
                                      [-3*sign, 30., -18.],
                                      [-3.5*sign, 8.32, -12.]])


def talar_travel(
```

## 40

```python
            if name[:-2] in ACHILLES_ACTIVE_N and b.startswith('ankle.'):
                guide, heel, tip = achilles_guides(name[-2:], y, joints['crown'][1]/1.75)
                yield i, a, a, x, guide, set(), set()
                yield i, a, b, guide, heel, left, right
                yield i, b, b, heel, tip, set(), set()
                continue
            if name[:-2] in ANKLE_ROUTES:
                ankle =
```

## 41

```python
    for i, (name, v, _, color) in enumerate(parts):
        if name.startswith('achilles.'):
            side = name[-2:]
            tendon, faces = _achilles_loft(v, frames['knee'+side][index],
                                           frames['ankle'+side][index], side, volumes[name])
            parts[i] = name, tendon, faces, color
    _iliopsoas_glide(parts, frames, index)
```

## 42

```python
def _achilles_loft(vertices, shin, foot, side, volume):
    """Sweep an elliptical tendon through the same guides as the solver."""
    start = vertices[0]
    origin = shin[:3, :3].T @ (start-shin[:3, 3])
    heel = foot[:3, :3].T @ (vertices[-1]-foot[:3, 3])
    # Neutral bind distance of the original tendon in the 1.75 m rig.
    scale = np.linalg.norm(origin-heel)/.167153
    guide, back, tip = achilles_guides(side, heel, scale)
    points = np.vstack((start, shin[:3, :3] @ guide+shin[:3, 3],
                        foot[:3, :3] @ back+foot[:3, 3], foot[:3, :3] @ tip+foot[:3, 3]))
    # Round each corner locally. Preserve the straight section at the heel.
    for _ in range(3):
        spans = np.diff(points, axis=0)
        pairs = np.stack((points[:-1]+.12*spans, points[1:]-.12*spans), axis=1)
        points = np.vstack((points[0], pairs.reshape(-1, 3), points[-1]))
    centre = points[1:-1]
    tangent = points[2:]-points[:-2]
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    axis = np.cross(tangent, foot[:3, 0])
    axis /= np.maximum(np.linalg.norm(axis, axis=1, keepdims=True), 1e-12)
    across = np.cross(axis, tangent)
    theta = np.arange(24)*np.pi/12
    radial = .008*across[:, None]*np.cos(theta[:, None])+.004*axis[:, None]*np.sin(theta[:, None])
    taper = np.clip(np.linalg.norm(centre-points[-1], axis=1)/(.014*scale), .03, 1.)
    rings = centre[:, None]+scale*taper[:, None, None]*radial
    return _closed_loft(np.vstack((start, rings.reshape(-1, 3), points[-1])), volume)


def _gluteal_glide(
```

## 43

```python
            # Guide a low insertion around the front of the shaft. Fade
            # the excursion at both ends of the distal 30% of the fan.
            insertion = mid[-1].mean(axis=0)
            close = smooth((.25-sign*insertion[0])/.045)*smooth((1.50-insertion[1])/.05)
            turn = np.sin(np.pi*np.clip((t-.70)/.30,0,1))**2
            rotation = smooth((facing+.03)/.22)*(1.-.65*smooth((facing-.35)/.32))
            centre += weight*turn*close*rotation*[-.018*sign,0.,.040]

            # Keep the medial edge outside serratus at the axillary turn.
            span = (sign*centre[round(.69*(rows-1)),:,0]).min()
            clearance = max(0., reach+.006-span)
            bow = np.sin(np.pi*np.clip((t-.35)/.65,0,1))**2
            centre += weight*clearance*bow*[sign,-.65,0.]

            # Relax the bend without moving the fixed insertion row.
            start = round(.625*(rows-1))
            for _ in range(4):
                centre[start:-1] += .3*weight*close*(
                    centre[start-1:-2]+centre[start+1:]-2*centre[start:-1])
            # The width and thickness of the insertion define the
            # approach direction that keeps the last strip from folding.
            edge = np.gradient(mid[-1], axis=0)
            tangent = sign*np.cross(edge, sheet[0,-1]-sheet[1,-1])
            tangent /= np.maximum(np.linalg.norm(tangent,axis=1,keepdims=True),1e-12)
            approach = ((centre[-1]-centre[-2])*tangent).sum(1)
            need = np.maximum(.005-approach, 0.)[:,None]
            centre[-2] -= weight*need*tangent*smooth((facing+.05)/.3)
```

## 44

```python
        if extension:
            _extended_teres(lookup['teres_major'+side], volumes,
                            frames['scapula'+side][index], frames['shoulder'+side][index],
                            sign, extension)
        elif wrap > 0:
            _teres_contact
```

## 45

```python
def _extended_teres(teres, volumes, blade, arm, sign, strength):
    """Carry the major belly around the scapular border into the humeral insertion."""
    name, vertices, faces, _ = teres
    if len(vertices) != 2 + 10*24:
        return
    origin, end = vertices[[0, -1]]
    basis = blade[:3, :3]*[sign, 1, 1]
    reach = (end-origin)@basis
    # Template guides in metres. Let the distal stations follow the insertion
    # more freely while keeping the proximal curve close to the blade.
    guides = np.array([[0., 0., 0.], [.023, .003, -.013], [.054, .021, -.010],
                       [.079, .043, .016], [.093, .055, .056]])
    guides[2:] += np.array([.06, .15, .30])[:, None]*(reach-[.115, .10, .12])
    targets = np.vstack([guides, guides[-1]*.45+reach*.55, reach])
    curve = CubicSpline([0, .12, .31, .51, .71, .86, 1], targets, bc_type='natural')
    path = curve(np.linspace(0, 1, 12))@basis.T+origin
    shaft = arm[:3, :3]
    path[-4] = .5*(path[-4]+end+shaft@[0., .019, -.023])
    path[-3] = end+shaft@[sign*.002, .004, -.021]
    path[-2] = end+shaft@[-sign*.001, -.001, -.009]

    # Transport one transverse axis so the tapered end cannot twist freely.
    tangents = path[2:]-path[:-2]
    lengths = np.linalg.norm(tangents, axis=1)
    if lengths.min() < 1e-9:
        return
    tangents /= lengths[:, None]
    axis = basis[:, 1]
    normals = []
    for tangent in tangents:
        axis = axis-(axis@tangent)*tangent
        length = np.linalg.norm(axis)
        if length < 1e-9:
            return
        axis /= length
        normals.append(axis)
    u = np.stack(normals)
    w = np.cross(tangents, u)
    angle = np.arange(24)*np.pi/12
    radius = np.array([4, 9, 13, 15, 15, 14, 12, 7, 4, 2])*.001
    section = (np.cos(angle)[None, :, None]*u[:, None]
               + .66*np.sin(angle)[None, :, None]*w[:, None])
    rings = vertices[1:-1].reshape(-1, 24, 3)
    rings += strength*(path[1:-1, None]+radius[:, None, None]*section-rings)
    vertices[:] = _restore(vertices, faces, 0, volumes[name])
```

## 46

```python
def _long_head_contact(triceps, major, arm, sign, volumes, strength):
    """Route the proximal long head behind the teres major insertion during extension."""
    name, vertices, faces, _ = triceps
    if len(vertices) != 2 + 6*24:
        return
    rings = vertices[1:-1].reshape(6, 24, 3)[:2]
    centres = rings.mean(axis=1)
    basis = arm[:3, :3]*[sign, 1., 1.]
    insertion = major[-1]
    origin = (vertices[0]-insertion)@basis
    guide = (centres[1]-insertion)@basis
    # The separation of the two attachments along the humeral axis increases
    # in overhead reach. Ease the tendon farther behind the crossing then.
    reach = np.clip((origin[1]-.043)/.014, 0., 1.)
    reach = reach*reach*(3.-2.*reach)
    guide[0] = max(guide[0], .021)
    guide[2] = min(guide[2]-.002, -.024)-.006*reach
    collar = .68*origin+.32*guide-[0., 0., .007*reach]
    path = np.vstack([collar, guide])@basis.T+insertion
    # Narrow the tendon locally and return the displaced volume to the loft.
    rings += strength*((path-centres)[:, None]-.55*(rings-centres[:, None]))
    vertices[:] = _restore(vertices, faces, 0, volumes[name])
```

## 47

```python
    # Clear the posterior fold when the origin swings behind the shaft.
    posterior = np.clip((-origin[2]-.022)/.010, 0., 1.)
    posterior *= np.clip((.016-origin[0])/.012, 0., 1.)
    path += posterior*np.array([[.018, 0., .016], [0., 0., .008]])@basis.T

    # The tendon must leave the inferior rim before following the arm.
    # Limit the initial excursion across the blade in its own moving frame.
    scapular = blade[:3, :3]*[sign, 1., 1.]
    exit_vector = (path[0]-vertices[0])@scapular
    exit_vector[0] = max(exit_vector[0], .010)
    exit_vector[1] = min(exit_vector[1], -.014)
    exit_vector[2] = np.clip(exit_vector[2], -.005, .005)
    path[0] = vertices[0]+exit_vector@scapular.T
```

## 48

```python
def _posterior_contact(parts, side, volumes, strength, arm, blade):
    """Separate the two crossing tendons and drape the posterior deltoid over them."""
    long_name, long_head, long_faces, _ = parts['triceps_long'+side]
    major_name, major, major_faces, _ = parts['teres_major'+side]
    if len(long_head) != 146 or len(major) != 242:
        return
    sign = 1. if side == '.L' else -1.
    tendon = long_head[1:-1].reshape(6, 24, 3)
    belly = major[1:-1].reshape(10, 24, 3)
    # Preserve crossing order even when the two axes intersect. The normal
    # reverses under reflection, so compensate on the contralateral side.
    normal = np.cross(tendon[1].mean(0)-tendon[0].mean(0),
                      belly[8].mean(0)-belly[6].mean(0))
    normal *= sign/max(np.linalg.norm(normal), 1e-9)
    overlap = .001+(tendon[:2]@normal).max()-(belly[7:9]@normal).min(1)
    distance = np.linalg.norm(tendon[:2].mean((0, 1))-belly[7:9].mean((0, 1)))
    near = np.clip((.045-distance)/.018, 0., 1.)
    first, second = strength*near*np.clip(overlap, 0., .018)
    # The shaft leaves little excursion for the long head. Spread most
    # of the correction across the neighbouring teres sections instead.
    tendon[:2] -= .025*max(first, second)*normal
    shift = np.array([.1*first, .4*first, first, second, .12*second])
    belly[5:] += .975*shift[:, None, None]*normal
    major[:] = _restore(major, major_faces, 0, volumes[major_name])
    long_head[:] = _restore(long_head, long_faces, 0, volumes[long_name])

    posterior = parts.get('deltoid_posterior'+side)
    if posterior is None or len(posterior[1]) != 242:
        return
    name, vertices, faces, _ = posterior
    rings = vertices[1:-1].reshape(10, 24, 3)
    centres = rings.mean(1)
    # Project each deltoid section onto the three proximal tendon segments.
    # Blend their contact normals to avoid jumps at segment boundaries.
    nodes = np.vstack([long_head[0], tendon[:3].mean(1)])
    segments = np.diff(nodes, axis=0)
    rel = centres[:, None]-nodes[:-1]
    length2 = (segments*segments).sum(-1)
    u = np.clip((rel*segments).sum(-1)/np.maximum(length2, 1e-12), 0., 1.)
    delta = rel-u[:, :, None]*segments
    outward = delta+.014*sign*arm[:3, 0]
    outward /= np.maximum(np.linalg.norm(outward, axis=-1, keepdims=True), 1e-9)
    radius = np.einsum('ijk,ilk->ijl', outward, centres[:, None]-rings).max(-1)
    # Approximate proximal tendon radii at the pole and first three rings.
    radii = np.array([0., .001, .004, .014])
    clearance = radius+.003+radii[:-1]+u*np.diff(radii)
    depth = np.clip(clearance-(delta*outward).sum(-1), 0., .024)
    distances = np.linalg.norm(delta, axis=-1)
    weights = np.exp(-(distances-distances.min(1, keepdims=True))/.005)
    weights /= weights.sum(1, keepdims=True)
    offsets = (outward*(weights*depth)[:, :, None]).sum(1)
    offsets = np.pad(offsets, ((1, 1), (0, 0)))
    smooth = .2*offsets[:-2]+.6*offsets[1:-1]+.2*offsets[2:]
    target = rings+1.8*smooth[:, None]
    # Exit behind the scapular spine. The original first section can
    # turn inside out, so taper the next section to the fixed origin.
    target[1:4] -= np.array([.016, .012, .004])[:, None, None]*blade[:3, 2]
    target[0] = .5*(vertices[0]+target[1])
    rings += strength*(target-rings)
    vertices[:] = _restore(vertices, faces, 0, volumes[name])
```

## 49

```python
    # Do not reverse the fold when the humerus turns past the crossing.
    inward = np.clip(-sign*(normal@arm[:3, 0])/.25, 0., 1.)
    first, second = strength*near*inward*np.clip(overlap, 0., .018)

    # The latissimus shares the insertion corridor. Transfer more motion
    # to the long head as the teres tendon approaches the fan.
    clearance = .020
    for band in ('thoracic', 'iliac', 'costal'):
        sheet = parts['latissimus_'+band+side][1]
        clearance = min(clearance, np.linalg.norm(sheet-belly[8].mean(0), axis=1).min())
    confined = np.clip((.018-clearance)/.006, 0., 1.)
    confined = confined*confined*(3.-2.*confined)
    tendon[:2] -= (.025+.50*confined)*max(first, second)*normal
    shift = np.array([.1*first, .4*first, first, second, .12*second])
    mobility = 1.-confined*np.array([.4, .5, .48, .93, 1.])
    belly[5:] += .975*(shift*mobility)[:, None, None]*normal
```

## 50

```python
def _deltoid_glide(parts, frames, index, volumes):
    """Wrap all three deltoid heads around the humerus into one fixed insertion."""
    lookup = {item[0]: item for item in parts}
    for side, sign in (('.L', 1.), ('.R', -1.)):
        heads = [lookup.get('deltoid_'+key+side) for key in ('anterior', 'lateral', 'posterior')]
        if any(head is None or len(head[1]) != 2+10*24 for head in heads):
            continue
        # Mirrored bind shaft coordinates in template mm. Positive Y runs
        # proximally, X points out of the shaft and Z faces anteriorly.
        arm = frames['shoulder'+side][index, :3, :3]*[sign, 1., 1.]
        cosine = np.sqrt(1.-.35**2)
        basis = arm@np.array([[cosine, -.35, 0.], [.35, cosine, 0.], [0., 0., 1.]])
        middle = heads[1][1]
        mid = (middle[1:-1].reshape(10, 24, 3)[4].mean(0)-middle[-1])@basis*1000.
        twist = np.arctan2(mid[2], mid[0]+10.)

        for (name, vertices, faces, _), spread in zip(heads, (1., 0., -1.)):
            rings = vertices[1:-1].reshape(10, 24, 3)
            local = (rings-vertices[-1])@basis*1000.
            centres = local.mean(1)
            # Unwrap about the lateral head so the other two stay on their
            # respective sides of the fan when the arm rolls.
            reference = twist+spread*1.3
            phase = np.arctan2(centres[4, 2], centres[4, 0]+10.)
            theta = reference+np.arctan2(np.sin(phase-reference), np.cos(phase-reference))
            angles = theta*np.array([.91, .74, .46, .19, .04])+spread*np.array([.14, .32, .49, .52, .36])
            heights = centres[4, 1]*np.array([.79, .59, .4, .23, .09])
            # Transport the last five sections around the shaft. Constrain
            # their inner edges, allowing space for the common tendon.
            offsets = local[5:]-centres[5:, None]
            radial = offsets[:, :, 0]*np.cos(theta)+offsets[:, :, 2]*np.sin(theta)
            tangent = -offsets[:, :, 0]*np.sin(theta)+offsets[:, :, 2]*np.cos(theta)
            tangent *= np.array([.96, .90, .83, .77, .72])[:, None]
            radius = np.hypot(centres[5:, 0]+10., centres[5:, 2])
            radius = np.maximum(radius, [18., 18., 18., 16., 14.]-radial.min(1))
            radial += radius[:, None]
            c, s = np.cos(angles)[:, None], np.sin(angles)[:, None]
            local[5:, :, 0] = -10.+radial*c-tangent*s
            local[5:, :, 1] = heights[:, None]
            local[5:, :, 2] = radial*s+tangent*c

            if spread >= 0:
                # Approximate the widening proximal shaft and head. The
                # posterior belly already shares the scapular contact solve.
                outward = centres[:5]+[10., 0., -2.]
                outward[:, 1] = 0.
                outward /= np.maximum(np.linalg.norm(outward, axis=1, keepdims=True), 1e-6)
                extent = ((local[:5]+[10., 0., -2.])*outward[:, None]).sum(2).min(1)
                limit = np.interp(centres[:5, 1], [75, 115, 140, 155, 180], [15, 18, 25, 25, 10])
                local[:5] += outward[:, None]*np.clip(limit-extent, 0., 21.)[:, None, None]
            rings[:] = local@basis.T*.001+vertices[-1]
            if spread > 0:
                # Avoid reversing the first ring at the clavicular origin.
                rings[0] = .5*(vertices[0]+rings[1])
            vertices[:] = _restore(vertices, faces, 0, volumes[name])
```

## 51

```python
            if spread < 0:
                # Follow the lateral edge of the scapular spine before the
                # belly turns toward the arm. Taper both ends of the shift
                # and retain the fixed origin on the fitted blade.
                blade = frames['scapula'+side][index, :3, :3]
                clearance = blade @ np.array([.007*sign, 0., -.005])
                rings[1:5] += np.array([.26, 1., .8, .25])[:, None, None]*clearance
                rings[0] = .5*(vertices[0]+rings[1])
            local = (rings-vertices[-1])@basis*1000.
```

## 52

```python
            p,q = meshes[posterior]
            blade = bone('scapula'+side)
            points = blade.reshape(-1,3)
            origin = points[np.linalg.norm(points-p[0],axis=1).argmin()]
            self.assertLess(np.linalg.norm(p[0]-origin), 1e-6, posterior)
            surface = p.copy()
            surface[0] = origin
            self.assertEqual(crossing_count(surface[q], blade, origin), 0, posterior)
```

## 53

```python
        check(attached, "deltoid insertion off display shaft");
        const auto &blade = get(b, "scapula" + side).xyz;
        const auto &posterior = get(a, "deltoid_posterior" + side).xyz;
        bool onSpine = false;
        for (size_t i = 0; i < blade.size(); i += 3)
            if (std::equal(posterior.begin(), posterior.begin() + 3, blade.begin() + i))
                onSpine = true;
        check(onSpine, "posterior deltoid origin off display blade");
```

## 54

```python
def _lateral_triceps_glide(parts, frames, index, volumes):
    """Leave space for the deltoid insertion and follow the moving long head."""
    lookup = {item[0]: item for item in parts}
    for side, sign in (('.L', 1.), ('.R', -1.)):
        lateral = lookup.get('triceps_lateral'+side)
        long_head = lookup.get('triceps_long'+side)
        if lateral is None or long_head is None or any(len(m[1]) != 146 for m in (lateral, long_head)):
            continue
        name, vertices, faces, _ = lateral
        arm = frames['shoulder'+side][index, :3, :3]*[sign, 1., 1.]
        outward = arm @ np.array([np.sqrt(1.-.35**2), .35, 0.])
        # The long head crosses the shoulder. Use its middle sections to
        # blend the two paths smoothly as it moves around the humerus.
        long_rings = long_head[1][1:-1].reshape(6, 24, 3)
        separation = (long_rings[2:4].mean((0, 1))-vertices[0]) @ outward
        blend = np.clip((separation+.016)/.020, 0., 1.)
        blend *= blend*(3.-2.*blend)
        # Lateral and anterior offsets (template mm). Keep the proximal
        # tendon narrow and restore volume through the free belly.
        offsets = np.array([[0,-4],[-4,-2],[7,-6],[15,-3],[14,0],[4,0]])
        travel = np.array([[3,1],[9,3],[10,6],[3,5],[2,4],[0,0]])
        shift = .001*(offsets+blend*travel) @ np.stack([outward, arm[:, 2]])
        rings = vertices[1:-1].reshape(6, 24, 3)
        centres = rings.mean(1, keepdims=True)
        gain = np.array([.58, .30, .72, 1., 1., .72])
        rings[:] = centres+(rings-centres)*gain[:, None, None]+shift[:, None]
        vertices[:] = _restore(vertices, faces, 0, volumes[name])
```

## 55

```python
        check(attached, "deltoid insertion off display shaft");
        const auto &lateral = get(a, "triceps_lateral" + side).xyz;
        bool onShaft = false;
        for (size_t i = 0; i < shaft.size(); i += 3)
            if (std::equal(lateral.begin(), lateral.begin()+3, shaft.begin()+i))
                onShaft = true;
        check(onShaft, "lateral triceps origin off display shaft");
```

## 56

```python
        # Work in the lateral/anterior plane. All clearances are template
        # millimetres. Both attachments of each muscle stay fixed.
        basis = np.stack([outward, arm[:, 2]], axis=1)

        def displace(sections, offsets):
            sections += .001*(np.asarray(offsets) @ basis.T)[:, None]

        # Keep the proximal tendon narrow as it passes the deltoid insertion.
        rings = vertices[1:-1].reshape(6, 24, 3)
        centres = rings.mean(1, keepdims=True)
        gain = np.array([.52, .27, .73, 1., 1., .72])
        rings[:] = centres+(rings-centres)*gain[:, None, None]
        displace(rings, [[0,-3], [-2,-1], [9,-2], [14,-1], [12,1], [3,1]])
        vertices[:] = _restore(vertices, faces, 0, volumes[name])

        # The long head crosses the shoulder. Limit its excursion towards
        # the lateral head and taper the correction into the common tendon.
        long_name, tendon, triangles, _ = long_head
        sections = tendon[1:-1].reshape(6, 24, 3)
        position = (sections.mean(1)-vertices[0]) @ basis*1000.
        limits = np.array([[-14.,-19.], [-18.,-24.], [-22.,-25.]])
        shift = np.minimum(limits-position[2:5], 0.)
        shift[0, 1] -= np.clip(position[0, 0]-9., 0., 9.)
        displace(sections[2:], np.vstack([shift, .42*shift[-1]]))
        tendon[:] = _restore(tendon, triangles, 0, volumes[long_name])

        # Fan the distal deltoid over the lateral head. Leave the scapular
        # exit and the last section at the humeral insertion unchanged.
        posterior = lookup.get('deltoid_posterior'+side)
        if posterior is not None and len(posterior[1]) == 242:
            head, belly, surface, _ = posterior
            rear = belly[1:-1].reshape(10, 24, 3)
            displace(rear[5:9], [[0,-2], [0,-5], [5,-6], [9,-3]])
            belly[:] = _restore(belly, surface, 0, volumes[head])
```

## 57

```python
        # The long head passes behind the medial belly. Ease the final
        # section onto the line of the common tendon without moving its pole.
        displace(sections[2:], [[0,-3], [0,-8], [3,-11], [2,-3]])
        distal = tendon[-1]+.10*(sections[4].mean(0)-tendon[-1])
        sections[5] += .68*(distal-sections[5].mean(0))

        # Only relax sharp turns at the glenoid. A larger correction here
        # can pull the proximal tendon through the scapular rim.
        first, second = sections[:2].mean(1)
        incoming, outgoing = first-tendon[0], second-first
        lengths = np.linalg.norm(incoming)*np.linalg.norm(outgoing)
        cosine = (incoming @ outgoing)/max(lengths, 1e-12)
        ease = .16*np.clip((.32-cosine)/.32, 0., 1.)
        sections[0] += ease*(.5*(tendon[0]+second)-first)
```

## 58

```python
        medial = lookup.get('triceps_medial'+side)
        if medial is not None and len(medial[1]) == 146:
            inner_name, inner, mesh, _ = medial
            deep = inner[1:-1].reshape(6, 24, 3)
            displace(deep, [[-3,-1], [-11,-1], [-16,-1], [-14,-1], [-6,1], [-1,1]])
            distal = inner[-1]+.24*(deep[4].mean(0)-inner[-1])
            deep[5] += .60*(distal-deep[5].mean(0))
            inner[:] = _restore(inner, mesh, 0, volumes[inner_name])
```

## 59

```python
            medial = 'triceps_medial'+side
            inner, surface = meshes[medial]
            self.assertAlmostEqual(abs(_volume6(inner, surface))/(6*volumes[medial]), 1., places=5)
            self.assertEqual(self_crossings(inner[surface]), 0, medial)
            np.testing.assert_allclose(inner[-1], w[-1], atol=1e-8, rtol=0.)
            self.assertEqual(crossing_count(w[r], inner[surface], w[-1]), 0, medial)
            self.assertEqual(crossing_count(inner[surface], shaft), 0, medial)
            lateral = 'triceps_lateral'+side
```

## 60

```python
def _thoracic_bend(frames, index):
    chest = frames['upper_chest'][index]
    up = frames['pelvis'][index,:3,:3].T @ chest[:3,1]
    return np.degrees(np.arctan2(up[2], up[1]))


def _extension_weight(bend):
    t = np.clip(-bend/7., 0., 1.)
    return t*t*(3.-2.*t)
```

## 61

```python
def _inferior_rim_exit(sections, origin, blade, strength):
    """Guide the proximal triceps tendon past the glenoid in the blade frame."""
    rings = sections[:2]
    centres = rings.mean(1)
    local = (centres-origin) @ blade*1000.
    target = local.copy()
    # During forward reach, the second section moves anteriorly relative
    # to the lateral edge. Release the lateral detour as the arm rises.
    reach = np.clip((local[1, 2]-.5*max(0., local[1, 0])-15.)/30., 0., 1.)
    target[0, 0] = max(local[0, 0], 15.-12.*reach)
    target[0, 1] = min(local[0, 1], -10.+5.*reach)
    target[0, 2] = np.clip(local[0, 2], 2., 5.+8.*reach)
    target[1, 0] += 14.-13.*reach
    target[1, 1] = min(local[1, 1], 8.)
    shift = .001*(target-local) @ blade.T
    rings += strength*(shift[:, None]-.38*(rings-centres[:, None]))
```

## 62

```python
        # In extension the posterior contact pass already routes this
        # tendon. Blend in the complementary path for upright and flexed poses.
        release = 1.-_extension_weight(_thoracic_bend(frames, index))
        if release > 0.:
            blade = frames['scapula'+side][index, :3, :3]*[sign, 1., 1.]
            _inferior_rim_exit(sections, tendon[0], blade, release)
        tendon[:] = _restore(tendon, triangles, 0, volumes[long_name])
```

## 63

```python
def _posterior_deltoid_contact(long_head, posterior, blade, release, volumes):
    """Share clearance near the infraglenoid origin during forward elevation."""
    tendon = long_head[1]
    path = tendon[1:-1].reshape(6, 24, 3)
    fan = posterior[1][1:-1].reshape(10, 24, 3)[2:5]
    reach = (path[1].mean(0)-tendon[0]) @ blade
    forward = reach[2]-.5*max(0., reach[0])
    u = np.clip((reach[1]+.038)/.021, 0., 1.)
    gain = np.clip((forward-.045)/.012, 0., 1.)*release*u*u*(3.-2.*u)
    if gain <= 0.:
        return

    # Restrict the separating plane to the anterior part of the fan.
    # Limit tendon travel to 0.54 mm to preserve scapular clearance.
    axis = blade @ np.array([.8, .6, 0.])
    floor = max(0., ((path[0]-tendon[0])@axis).max())+.004
    offset = fan-tendon[0]
    depth = np.maximum(floor-offset@axis, 0.)
    amount = gain*depth*np.clip((offset@blade[:, 2]+.022)/.018, 0., 1.)
    peak = amount.max()
    if peak <= 0.:
        return
    fan += amount[:, :, None]*axis
    path[:2] -= np.array([.06, .04])[:, None, None]*min(.009, peak)*axis
    for name, vertices, faces, _ in (long_head, posterior):
        vertices[:] = _restore(vertices, faces, 0, volumes[name])
```

## 64

```python
def _teres_origin_clearance(major, origin, blade, volumes):
    """Guide the teres major belly past the fixed long-head origin."""
    name, vertices, faces, _ = major
    rings = vertices[1:-1].reshape(10, 24, 3)[6:8]
    distance = np.linalg.norm((rings[0].mean(0)-origin) @ blade)
    if distance >= .017:
        return
    # Template metres. Ease both adjacent sections anteromedially,
    # keeping the humeral insertion and scapular attachment fixed.
    u = min(1., (.017-distance)/.011)
    offsets = np.array([[-.006, 0., .009], [-.003, 0., .003]]) @ blade.T
    rings += (u*u*(3.-2.*u))*offsets[:, None]
    vertices[:] = _restore(vertices, faces, 0, volumes[name])
```

## 65

```python
def _teres_origin_section(major, blade, volumes):
    """Keep the first teres section facing along the path out of the scapula."""
    name, vertices, faces, _ = major
    first, second = vertices[1:49].reshape(2, 24, 3)
    centre = first.mean(0)
    next_centre = second.mean(0)
    chord = next_centre - vertices[0]
    # Two quarter-turn samples give the signed orientation of the ring.
    normal = np.cross(first[0]-centre, first[6]-centre)
    alignment = (normal @ chord) / max(np.linalg.norm(normal)*np.linalg.norm(chord), 1e-12)
    if alignment >= .80:
        return
    u = np.clip((.80-alignment)/.65, 0., 1.)
    # Preserve the detour around the inferior angle. A straight cone
    # between the attachment and the next ring cuts through the blade.
    axis = centre - vertices[0] + .32*chord
    axis /= max(np.linalg.norm(axis), 1e-12)
    radial = second - next_centre
    radial -= np.outer(radial @ axis, axis)
    target = centre - .0015*blade[:,2] + .5*radial
    first += u*u*(3-2*u)*(target-first)
    vertices[:] = _restore(vertices, faces, 0, volumes[name])
```

## 66

```python
def infer_missing_clavicles(pose):
    """Retarget chest-relative arms with absent collar motion to the T bind.

    Call only for sources known to omit both clavicle channels. The resting
    offset cancels skeleton()'s bind rotation. Share elevation as in the
    scapula reference sweep, factoring it out of each humerus exactly once.
    """
    result = np.array(pose, dtype=float, copy=True)
    if np.any(result[:, 13:15]):
        raise ValueError('expected empty clavicle channels')
    for i, sign in enumerate((1, -1)):
        arm = R.from_rotvec(result[:, 16+i])
        direction = arm.apply([sign, 0., 0.])
        elevation = np.arccos(np.clip(-direction[:, 1], -1., 1.))
        collar = R.from_euler('z', sign*(.15*elevation-.45)[:, None])
        result[:, 13+i] = collar.as_rotvec()
        result[:, 16+i] = (collar.inv()*arm).as_rotvec()
    return result
```

## 67

```python
def _teres_posterior_glide(major, blade, arm, collar, bend, volumes):
    """Carry the major around the scapular rim under combined flexion and rotation."""
    # The long head bounds lateral travel. Release before overhead reach,
    # and let the existing thoracic guides handle trunk flexion.
    limits = np.clip([(.16-abs(collar))/.08, (.975-arm[1,1])/.05,
                      (arm[1,1]-.60)/.20, (arm[2,1]-.08)/.25,
                      (.70-arm[2,1])/.17, (-arm[0,2]-.05)/.15,
                      1.-abs(bend)/8.], 0., 1.)
    weight = np.prod(limits**2*(3.-2.*limits))
    if weight <= 0.:
        return
    name, vertices, faces, _ = major
    rings = vertices[1:-1].reshape(10, 24, 3)
    # Mirrored scapular coordinates in template millimetres. The distal
    # two rings and both attachments retain their humeral and blade anchors.
    path = np.array([[13,6,-12], [27,12,-25], [45,22,-26], [60,33,-10],
                     [65,43,3], [72,52,20], [79,59,37]])
    target = vertices[0] + .001*(path @ blade.T)
    rings[:7] += weight*(target-rings[:7].mean(1))[:,None]
    lateral = (rings[7].mean(0)-vertices[0]) @ blade[:,0]
    rings[7] += weight*max(.085-lateral, 0.)*blade[:,0]
    _teres_origin_section(major, blade, volumes)
    vertices[:] = _restore(vertices, faces, 0, volumes[name])
```

## 68

```python
    # Only slide when the long head lies on the outer side. Near a
    # crossing of the axes the adjacent medial head also constrains travel.
    contact = overlap.clip(0)
    clearance = -np.sum((radial @ axis)*contact)/contact.sum()
    if clearance <= 0.:
        return
    confidence = min(clearance/.006, 1.)
    load *= confidence**2*(3.-2.*confidence)
    load[[0, -1]] = 0.
```

## 69

```python
    # A shortened sheet folds near the lateral edge if its pressure peak
    # stays at mid-belly. Move the peak towards the insertion as it shortens.
    name, vertices, faces, _ = upper
    fraction = abs(_volume6(vertices, faces))/(6*volumes[name])
    compression = np.clip((.8-fraction)/.2, 0., 1.)
    profile = np.sin(np.pi*np.linspace(0., 1., 17)**(2.+.75*compression))
    profile[-1] = 0.
    displacement = profile[:, None, None]*min(.021, amount)*anterior
    strip += displacement
    # The native sheet can lose over half its volume in overhead rotation.
    # Solve once even at zero pressure so entering contact cannot change
    # the available thickness correction. Keep both tendons and seams fixed.
    vertices[:] = _restore(vertices, faces, 9, volumes[name], max_growth=1.75)
    if amount > 0.:
        name, vertices, faces, _ = lower
        taper = .5+.5*np.cos(np.linspace(0., np.pi, 9))
        vertices.reshape(2, 17, 9, 3)[:] += displacement*taper[:, None]
        vertices[:] = _restore(vertices, faces, 9, volumes[name])
```

## 70

```python
def _coracoid_clearance(lookup, side, volumes, arm, chest):
    """Carry the anterior deltoid over the fixed coracoid and shared tendon."""
    head = lookup.get('deltoid_anterior'+side)
    tendon = lookup.get('coracobrachialis'+side)
    if head is None or tendon is None or len(head[1]) != 2+10*24:
        return
    u = np.clip((.98-arm[:, 1]@chest[:, 1])/.45, 0., 1.)
    if u <= 0.:
        return
    name, vertices, faces, _ = head
    rings = vertices[1:-1].reshape(-1, 24, 3)
    # Radial clearance is ambiguous when the tendon passes through the
    # centreline. Route consistently anterior and superior in chest space.
    outward = .45 if side == '.L' else -.45
    direction = chest @ np.array([outward, 1., 1.3])
    direction /= np.linalg.norm(direction)
    delta = rings[:4].mean(1)-tendon[1][0]
    proximity = np.exp(-.5*np.sum(delta**2, axis=1)/.023**2)
    load = u*u*(3.-2.*u)*np.tanh(proximity.sum())
    profile = np.array([.57, .97, 1., .76, .4, .15])
    rings[:6] += .0288*load*profile[:, None, None]*direction
    vertices[:] = _restore(vertices, faces, 0, volumes[name])
```
