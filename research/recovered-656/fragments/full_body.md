# full_body.py 相关代码片段

按修改记录中的出现顺序提取多行字符串。包含替换前后的片段、试验版本和同次编辑的其他文件片段，未必都属于标题文件。保留缩进，不可直接拼接执行。

## 1

```python
        # geometry.cpp bend_knee: condylar offset, tibial roll and patellar glide.
        axis = knee + scale*np.array([0., .020, -.006])
        roll = np.clip(pose[:, 4+k, 0]/np.deg2rad(120), 0, 1)**2 * scale
        shin = f['knee'+tag] = pivot(hip, axis, local[:, 4+k])
        shin[:, :3, 3] -= shin[:, :3, 1] * (.0016*roll[:, None])
        cap = f['patella'+tag] = pivot(hip, axis, R.from_rotvec(.5*pose[:, 4+k]).as_matrix())
        cap[:, :3, 3] -= cap[:, :3, 2] * (.012*roll[:, None])
```

## 2

```python
        # Use the acromioclavicular pivot from shoulder.cpp. Subtract the
        # collar's contribution so that elevation is not counted twice.
        ac = shoulder + scale*np.array([-.011*sign, .020, -.018])
        collar_axis = collar[:, :3, :3] @ (ac-joints['clavicle'+tag])
        vertical = np.sum(collar_axis * chest[:, :3, 1], axis=1)
        base = ac - joints['clavicle'+tag]
        rise = np.arcsin(np.clip(vertical/np.linalg.norm(base), -1, 1)) - np.arcsin(base[1]/np.linalg.norm(base))
        blade = np.clip(.32*np.maximum(0, elevation-.30)-rise, -.2, .77)
        m = f['scapula'+tag] = pivot(collar, ac, R.from_euler('z', sign*blade[:, None]).as_matrix())
```

## 3

```python
def seat_blade(chest, blade, ac, sign, scale):
    """Rotate around AC to keep the inferior angle on a curved thorax proxy."""
    tip = ac + scale*np.array([-.101*sign, -.155, -.071])
    chest_inv = chest[:, :3, :3].transpose(0, 2, 1)
    centre = (chest_inv @ (apply(blade, ac)-chest[:, :3, 3])[:, :, None])[:, :, 0]
    u = (chest_inv @ blade[:, :3, :3]) @ (tip-ac)
    goal = centre+u
    # Limit lateral travel and use the same sagittal curvature as shoulder.cpp.
    goal[:, 0] = sign*np.minimum(sign*goal[:, 0], .16*scale)
    goal[:, 2] = tip[2]+(goal[:, 0]**2-tip[0]**2)/(.9*scale)
    v = goal-centre
    length = np.linalg.norm(tip-ac)
    v[:, 1] = -np.sqrt(np.maximum(0, length**2-v[:, 0]**2-v[:, 2]**2))
    axis = np.cross(u, v)
    sine = np.linalg.norm(axis, axis=1)
    angle = np.arctan2(sine, np.sum(u*v, axis=1))
    correction = R.from_rotvec(axis*(np.minimum(angle, .65)/np.maximum(sine, 1e-12))[:, None])
    relative = chest_inv @ blade[:, :3, :3]
    return pivot(blade, ac, relative.transpose(0, 2, 1) @ correction.as_matrix() @ relative)
```

## 4

```python
        # Split elbow swing from axial pronation. Keep the ulna on the
        # swing frame and let the radius and hand carry the full orientation.
        radius = f['radius'+tag] = f['elbow'+tag]
        q = R.from_matrix(local[:, 18+k]).as_quat()
        twist = 2*np.arctan2(q[:, 0], q[:, 3])
        d = joints['wrist'+tag]-joints['elbow'+tag]
        axis = sign*d/np.linalg.norm(d)
        f['ulna'+tag] = pivot(radius, joints['elbow'+tag], R.from_rotvec(-twist[:, None]*axis).as_matrix())
```

## 5

```python
                self.assertTrue(self.j.keys() <= frames.keys())
                if count == 55:
                    chin = np.array([0, 1.55, .07])
                    delta = apply(frames['jaw'], chin)-apply(frames['head'], chin)
                    self.assertLess(delta[1, 1], -.01)
                    np.testing.assert_allclose(delta[0], 0, atol=1e-10)
```

## 6

```python
    root = trans
    if build is None:
        tracked = track(pose, fps)
    else:
        if __package__:
            from .core_dynamics import solve
        else:
            from core_dynamics import solve
        tracked, root, diag = solve(joints, pose, fps, trans, build, planted, payload)
        samples = np.column_stack([np.arange(len(pose))/fps, *diag.values()])
        if not np.isfinite(samples).all():
            raise ValueError('non-finite dynamics diagnostics')
        np.savetxt(output/'loads.csv', samples, header='time_s,'+','.join(diag),
                   delimiter=',', comments='', fmt='%.9g')
        np.savez_compressed(output/'motion.npz', local_rad=tracked, root_m=root, fps=fps)
```

## 7

```python
        # Share the sagittal correction across the leg chain. A deeper
        # thigh rotation is cancelled at the knee to limit ankle deviation.
        tilt = R.from_euler('x', .78*correction[:, None])
        solved[:, 0] = (tilt*R.from_rotvec(solved[:, 0])).as_rotvec()
        share = R.from_euler('x', .6*correction[:, None])
        for side in (0, 1):
            solved[:, 1+side] = (R.from_rotvec(solved[:, 1+side])*share).as_rotvec()
            solved[:, 4+side] = (share.inv()*R.from_rotvec(solved[:, 4+side])).as_rotvec()
```

## 8

```python
    if ground is not None:
        if planted:
            raise ValueError('cannot combine measured and estimated support')
        ground.reactions(force, moment, p, diag)
    if planted:
        # Sample
```

## 9

```python
    fixed = None
    if lock_feet:
        if not planted or ground is not None:
            raise ValueError('fixed feet require double support without force plates')
        fixed = skeleton(joints, pose[:1], trans[:1])[1][0,7:9].copy()
        fixed[:,1] = joints['ankle.L'][1]
    solved = drive
```

## 10

```python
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
```

## 11

```python
        # The talar dome rolls under the tibia in plantar flexion.
        # Move the common pivot posteriorly over the first 0.2 rad.
        # For a local offset d the world translation is (shin-foot) @ d.
        flex = np.clip(pose[:,7+k,0]/.20, 0., 1.)
        travel = .006*scale*flex**2*(3-2*flex)
        foot[:,:3,3] += travel[:,None]*(foot[:,:3,2]-shin[:,:3,2])
        # Share inversion and axial rotation with the subtalar joint.
```

## 12

```python
    knots, offsets, weights, stations = guide
    # Bring the mid-thigh course closer to the vastus while preserving
    # the junction tangent and distal knee guide. The first interior
    # guide gives the lateral direction and template scale (6 mm).
    u = np.clip(np.minimum(stations/.30, (.78-stations)/.34), 0., 1.)
    drape = (u*u*(3.-2.*u))[:, None]*(5./6.)*offsets[1]
```

## 13

```python
        # Share overhead rotation with SC elevation and retraction. Rotating
        # only the blade moves its inferior angle away from the rib cage.
        # Blend in chest space so both arms use the same thoracic axes.
        high = np.clip((elevation-np.radians(75))/np.radians(70), 0., 1.)
        share = (high*high*(3-2*high))[:, None]
        sc_turn = R.from_euler('yz', share*[3.*sign, 5.*sign], degrees=True)
        collar = f['clavicle'+tag] = chest_turn(
            collar, joints['clavicle'+tag], sc_turn.as_matrix())
        ac_turn = R.from_euler('zx', share*[3.*sign, -4.], degrees=True)
        m = chest_turn(m, ac, ac_turn.as_matrix())
        m[:,:3,3] += apply(collar, ac)-apply(m, ac)
```

## 14

```python
def ac_rotation(relative):
    """Relative blade rotation before seating, in radians.

    With the paired display meshes a pure downward AC turn leaves 2.65 mm
    at 5 degrees, 1.20 mm at 7 and intersects at 9. Ease into the 7-degree
    bound without changing the neutral or upward branch.
    """
    onset = np.deg2rad(-5.)
    width = np.deg2rad(2.)
    excess = np.minimum(relative-onset, 0.)
    return np.clip(relative, onset, .77) + width*np.tanh(excess/width)


def seat_blade(
```
