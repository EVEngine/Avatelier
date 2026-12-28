# core_dynamics.py 相关代码片段

按修改记录中的出现顺序提取多行字符串。包含替换前后的片段、试验版本和同次编辑的其他文件片段，未必都属于标题文件。保留缩进，不可直接拼接执行。

## 1

```python
        ground = None
        if plates:
            if __package__:
                from .ground_replay import Ground
            else:
                from ground_replay import Ground
            ground = Ground(plates, rig, len(pose))
        tracked, root, diag = solve(joints, pose, fps, trans, build, planted, payload, network, ground)
```

## 2

```python
    def contacts(self, frames):
        # The lowest vertex and its fore-aft lever on each foot.
        def low(key):
            m = frames[key]
            hull = self.hulls[key]
            idx = (m[:,1,:3]@hull.T).argmin(axis=1)
            return np.einsum('nij,nj->ni',m[:,:3,:3],hull[idx])+m[:,:3,3]
        points = []
        for side in ('.L','.R'):
            toe, heel = low('toe'+side), low('ankle'+side)
            points.append(np.where((toe[:,1]<heel[:,1])[:,None],toe,heel))
        return np.stack(points,axis=1)

    def register(self, pose, trans, blades, fps):
        # Fit the two support heights with a common sagittal correction.
        # Divide the rotation equally between the pelvis and hips, then
        # counter-rotate the lumbar frame to retain the upper-body direction.
        frames, _ = skeleton(self.joints, pose, trans, blades)
        before = self.contacts(frames)
        load = np.maximum(0.,self.force[:,:,1])
        shared = np.clip((load.min(axis=1)-10.)/40.,0.,1.)
        # Anticipate heel strike but never flatten an entire swing phase.
        from scipy.ndimage import maximum_filter1d
        shared = maximum_filter1d(shared, size=2*round(.045*fps)+1)
        pitch = np.zeros(len(pose))
        adjusted = pose.copy()
        pelvis = R.from_rotvec(pose[:,0])
        points = before
        for _ in range(3):
            gap = points[:,0]-points[:,1]
            dz = gap[:,2]
            delta = gap[:,1]*dz/(dz**2+.03**2)
            pitch = gaussian_filter1d(np.clip(pitch+delta, -.10,.10)*shared,
                                      max(.5,.024*fps))
            half = R.from_euler('x', pitch[:,None]*.5)
            local = pelvis.inv()*half*pelvis
            adjusted[:,0] = (half*pelvis).as_rotvec()
            for idx in (1,2,3):
                turn = local.inv() if idx == 3 else local
                adjusted[:,idx] = (turn*R.from_rotvec(pose[:,idx])).as_rotvec()
            frames, _ = skeleton(self.joints, adjusted, trans, blades)
            points = self.contacts(frames)
        foot = points[:,:,1]
        vertical = np.maximum(load-20.,0.)
        offset = -(vertical*foot).sum(axis=1)/vertical.sum(axis=1).clip(min=1.)
        offset = gaussian_filter1d(offset, max(.5, fps*.025))
        offset = np.maximum(offset, -foot.min(axis=1))
        corrected = trans.copy()
        corrected[:,1] += offset
        self.height = foot+offset[:,None]
        self.pitch = np.rad2deg(pitch)
        return adjusted, corrected
```

## 3

```python
def plant_feet(joints, pose, trans, blades, anchors):
    """Fit the inter-ankle span with minimum world-space pelvis and hip turns."""
    out, root = pose.copy(), trans.copy()
    for _ in range(5):
        f, x = skeleton(joints, out, root, blades)
        span = x[:,7]-x[:,8]
        error = anchors[0]-anchors[1]-span
        if np.max(np.abs(error)) < 1e-8:
            break
        arms = (span, x[:,7]-x[:,1], x[:,2]-x[:,8])
        jac = np.concatenate([np.cross(np.eye(3), a[:,None]).transpose(0,2,1)
                              for a in arms], axis=2)
        jt = jac.transpose(0,2,1)
        step = jt @ np.linalg.solve(jac@jt + 1e-7*np.eye(3), error[...,None])
        turns = [R.from_rotvec(v) for v in np.split(step[:,:,0], 3, axis=1)]
        pelvis = turns[0]*R.from_rotvec(out[:,0])
        out[:,0] = pelvis.as_rotvec()
        for i in (1,2):
            out[:,i] = (pelvis.inv()*turns[i]*pelvis*R.from_rotvec(out[:,i])).as_rotvec()
    f, x = skeleton(joints, out, root, blades)
    root += (anchors-x[:,7:9]).mean(axis=1)
    for i in (0,1):
        shin = R.from_matrix(f[BODY[4+i]][:,:3,:3])
        forward = f[BODY[7+i]][0,:3,2]
        flat = R.from_euler('y', np.arctan2(forward[0], forward[2]))
        out[:,7+i] = (shin.inv()*flat).as_rotvec()
        out[:,10+i] = 0
    return out, root


def balance_stance(joints, pose, fps, trans, payload, blades, fixed=None):
```

## 4

```python
def support_confidence(height):
    """Estimate single support from the opposite sole's clearance."""
    gap = height[:, ::-1] - height
    trust = np.clip((gap - .01)/.075, 0., 1.)
    return trust**2 * (3 - 2*trust)


def smooth_stance_ankles(parts, frames, pose, fps):
    """Damp brief ankle fluctuations before fitting the supporting leg."""
    from scipy.ndimage import gaussian_filter1d

    height, _ = sole_motion(parts, frames, fps)
    confidence = support_confidence(height)
    weight = gaussian_filter1d(confidence, .03*fps, axis=0)
    # Local ankle vectors are already constrained well below the pi wrap.
    # A symmetric kernel keeps the timing of the motion offline.
    ankle = pose[:, 7:9]
    filtered = gaussian_filter1d(ankle, .02*fps, axis=0)
    result = pose.copy()
    result[:, 7:9] += weight[:, :, None] * (filtered - ankle)
    return result


def stabilize_support(
```

## 5

```python
        # With inferred support, matching heights alone can raise the
        # planted foot and force a compensating drop of the whole pelvis.
        # Keep the mean height near the original lower sole as well.
        if preserve_floor:
            floor = self.contacts(frames)[:, :, 1].min(axis=1)
            damping = np.diag([.0001, 1., 1., .02])
        else:
            damping = np.diag([.0001, .42, .42])
        # Pelvis pitch
```

## 6

```python
        def floor_support(frames, original, registered):
            centres, _ = plantar_motion(floor_parts, frames, fps)
            height, _ = sole_motion(floor_parts, frames, fps)
            shift = registered - original
            return centres + shift[:, None, :], height + shift[:, 1:2]

    solved = drive
```

## 7

```python
        support = None
        if floor_parts is not None and network is not None:
            # Register provisionally for fibre recruitment. Start each pass
            # at the input translation so floor corrections never accumulate.
            frames, _ = skeleton(joints, aligned, origin, blades)
            belt = estimate_belt_speed(floor_parts, frames, origin, fps)
            registered = register_floor(floor_parts, frames, origin, fps, belt_speed=belt)
            support = floor_support(frames, origin, registered)
            origin = registered
        moments, inertia, _ = loads(joints, aligned, fps, origin, planted, payload=payload,
                                    blades=blades, ground=ground, support=support)
```

## 8

```python
        if support is not None:
            # An estimated support wrench can exceed motor capacity when
            # registration accelerates abruptly. Keep the full residual for
            # reporting, but restrict feedback to the compliant regime.
            size = np.linalg.norm(moments, axis=-1)
            moments *= np.minimum(1., CAPACITY / np.maximum(size, 1e-10))[..., None]
            # The free base has no parent actuator to react against.
            moments[:, 0] = 0.
        solved = respond(drive, fps, moments, inertia)
```
