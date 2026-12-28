# fibre_network.py 相关代码片段

按修改记录中的出现顺序提取多行字符串。包含替换前后的片段、试验版本和同次编辑的其他文件片段，未必都属于标题文件。保留缩进，不可直接拼接执行。

## 1

```python
            direction = (end-start)/np.maximum(length[:,None], 1e-6)
            pulley = self.pulleys.get(self.names[i])
            if pulley is not None:
                # The guide and origin are rigidly attached to the same
                # scapula. Differentiate the blended path w.r.t. insertion,
                # including the change in engagement, for virtual work.
                eye = apply(frames[a], pulley)
                up = frames[a][:,:3,1]
                height = np.sum((end-apply(frames[a], y))*up, axis=1)
                u = np.clip(height/.060, 0., 1.)
                weight = u*u*(3-2*u)
                distal = np.linalg.norm(end-eye, axis=1)
                extra = np.linalg.norm(pulley-x)+distal-length
                tangent = (end-eye)/np.maximum(distal[:,None], 1e-6)
                direction += weight[:,None]*(tangent-direction)
                direction += (extra*6*u*(1-u)/.060)[:,None]*up
                length += weight*extra
                # The distributed guide reaction is equivalent to the
                # opposite resultant at the insertion for a rigid blade.
                start = end
            extension[:,i] += length-np.linalg.norm(y-x)
```

## 2

```python
# OpenSim Gait2392 max_isometric_force (N), rounded per compartment.
# A shared activation represents parallel heads in the reduced hip model.
# quadriceps is the biarticular rectus line, hamstrings the biceps long
# head. Vasti and the two semis have their own lines. Leave iliopsoas
# on the geometric estimate until its pelvic wrapping is represented.
HIP_ACTIVE_N = {
    'gluteus': 573 + 819 + 552, 'gluteus_medius': 819 + 573 + 653,
    'gluteus_minimus': 270 + 285 + 323, 'piriformis': 444,
    'quadratus_femoris': 381, 'tensor_fasciae_latae': 233, 'sartorius': 156,
    'quadriceps': 1169, 'hamstrings': 896, 'semitendinosus': 410,
    'semimembranosus': 1288, 'adductors': 381 + 343 + 488,
    'adductor_longus': 627, 'adductor_brevis': 429, 'gracilis': 162,
}


def owner(frame):
```

## 3

```python
def hip_slide(brim, front, back, centre, up):
    """Slide the anterior guide towards the return point in deep flexion.

    Height is measured in the femur frame. Return both the fraction and
    its derivative with respect to the brim in that frame (world basis).
    """
    height = np.sum((brim-centre)*up, axis=1)
    u = np.clip((-height-.034)/.026, 0., 1.)
    fraction = u*u*(3-2*u)
    gradient = (-6*u*(1-u)/.026)[:, None]*up
    return front + fraction[:, None]*(back-front), fraction, gradient


class Network:
```

## 4

```python
            if a == 'pelvis' and self.names[i].startswith(('iliacus.', 'psoas_major.')):
                centre = xyz[:, BODY.index(b)]
                back = apply(frames[b], joints[b] + [y[0]-joints[b][0], -.051, -.024])
                guide, fraction, grad = hip_slide(start, end, back, centre, frames[b][:,:3,1])
                delta = back-end
                span = np.linalg.norm(delta, axis=1)
                gap = np.linalg.norm(guide-start, axis=1)
                tangent = (guide-start)/np.maximum(gap[:,None], 1e-9)
                # The following rigid span already contributes zero strain.
                # Subtract its released length here. Differentiate the two
                # spans together to include work of the sliding contact.
                length = gap - fraction*span
                direction = tangent + (span-(delta*tangent).sum(1))[:,None]*grad
                # Equivalent resultant about the femur at the pelvic point.
                end = start
            pulley = self.pulleys.get(self.names[i])
```

## 5

```python
                auto &femur = o.frames.at("hip" + tag);
                auto front = femur.apply(hip + P{medial, -48, 22 + offset} * scale);
                auto back = femur.apply(hip + P{medial, -51, -24} * scale);
                // Match hip_slide in fibre_network.py. Release the anterior
                // guide before the pelvic brim passes it in deep flexion.
                double height = (inverse(femur, brim).y - hip.y) / scale;
                double slide = std::clamp((-height - 34) / 26, 0., 1.);
                front = front + (back - front) * (slide * slide * (3 - 2 * slide));
```

## 6

```python
def guided_length(chord, guides):
    stations, offsets = guides
    du = np.diff(np.r_[0., stations, 1.])
    steps = np.diff(np.pad(offsets, ((1, 1), (0, 0))), axis=0)
    return np.linalg.norm(chord[..., None, :]*du[:, None]+steps, axis=-1).sum(-1)


def lateral_lengths(rotation, centre, scale, origin, seam, tip, guides):
    # In femur coordinates the proximal anchor moves with the pelvis and
    # the distal anchor follows tibial roll. Each span crosses one joint.
    hip, knee = rotation
    start = centre[0]+R.from_rotvec(hip).inv().apply(origin-centre[0])
    axis = centre[1]+scale*np.array([0., .020, -.006])
    roll = scale*np.clip(knee[:, 0]/np.deg2rad(120), 0, 1)**2
    end = axis+R.from_rotvec(knee).apply(tip-axis-.0016*roll[:, None]*[0, 1, 0])
    return guided_length(seam-start, guides[0]), guided_length(end-seam, guides[1])


def spatial_samples(rotation, h):
    delta = R.from_rotvec(h*np.vstack((np.eye(3), -np.eye(3))))
    perturbed = delta.as_matrix()[:, None] @ R.from_rotvec(rotation).as_matrix()
    return R.from_matrix(perturbed.reshape(-1, 3, 3)).as_rotvec()
```

## 7

```python
            if base == 'tensor_fasciae_latae':
                # Nominal junction for the reduced solver. The displayed
                # seam additionally follows the local activated radius.
                span = np.linalg.norm(y-table['vastus_lateralis'+tag][3])
                seam = y + span/70*np.array([42 if tag == '.L' else -42, 0, 8])
                tip = table['iliotibial_tract'+tag][4]
                guides = lateral_guides(tag, span)
                self.lateral[i] = (x, seam, tip, guides)
                lengths[-1] = guided_length(seam-x, guides[0])
                centres[-1] = (x+seam)/2+guides[0][1].mean(axis=0)
```

## 8

```python
            if i in self.lateral:
                hip = owner(b)
                knee = hip+3
                centres = (joints[b], joints[BODY[knee]])
                args = (centres, joints['crown'][1]/1.75, *self.lateral[i])
                angles = (pose[:, hip], pose[:, knee])
                proximal, distal = lateral_lengths(angles, *args)
                _, seam, tip, guides = self.lateral[i]
                # Series tendon excursion is normalized by muscle length.
                extension[:, i] = proximal-self.length[i]+distal-guided_length(tip-seam, guides[1])
                h = 1e-5
                spans = lateral_lengths(tuple(spatial_samples(q, h) for q in angles), *args)
                for node, parent, values in zip((hip, knee), (a, b), spans):
                    lengths = values.reshape(6, -1)
                    gradient = (lengths[:3]-lengths[3:]).T/(2*h)
                    indices.append(node)
                    fibres.append(i)
                    arms.append(-np.einsum('nij,nj->ni', frames[parent][:, :3, :3], gradient))
                continue
```

## 9

```python
    # Linear in both endpoints. The condylar guide stays fixed even when
    # the proximal junction slides independently in each frame.
    influence = 1.-knots
    influence[-2] = 0.
    return (tip + weights @ offsets
            + (weights @ influence)[:, None]*(seam-tip)[..., None, :]
            + weights[:, -1, None]*(end-tip)[..., None, :])
```

## 10

```python
                origin, seam, tip, guides = self.lateral[i]
                scale = joints['crown'][1]/1.75
                angles = (pose[:, hip], pose[:, knee])
                moving = seam
                if slide is not None:
                    outward = 1 if hip == 1 else -1
                    moving = seam + slide[:, hip-1, None]*[outward, 0., 0.]
                proximal, distal = lateral_lengths(angles, centres, scale, origin, moving, tip, guides)
                # Reference length stays at the unloaded junction.
                extension[:, i] = proximal-self.length[i]+distal-tract_length(seam, tip, tip, guides[1])
                h = 1e-5
                if moving.ndim == 2:
                    # Partial derivative at fixed internal displacement.
                    moving = np.tile(moving, (6, 1))
                spans = lateral_lengths(tuple(spatial_samples(q, h) for q in angles),
                                        centres, scale, origin, moving, tip, guides)
```

## 11

```python
        paths = self.paths(joints, pose, trans, blades)
        torque, state = self._recruit(paths, fps, demand, fascia)
        if not fascia:
            return torque, state

        # One quasi-static predictor/corrector step, with columns L and R.
        # The support fit is in template metres, not subject-specific tissue
        # stiffness. Tension pulls against the lateral vastus only in compression.
        scale = joints['crown'][1]/1.75
        slide = np.zeros((len(pose), 2))
        contact = np.zeros_like(slide)
        for i, (origin, seam, tip, guides) in self.lateral.items():
            side = self.names[i][-2:]
            k = int(side == '.R')
            j = self.names.index('vastus_lateralis'+side)
            centres = joints['hip'+side], joints['knee'+side]
            angles = pose[:, 1+k], pose[:, 4+k]
            h = 1e-5
            normal = np.array([1-2*k, 0., 0.])
            # Virtual work along the outward normal, including both spans.
            def excursion(delta):
                a, b = lateral_lengths(angles, centres, scale, origin,
                                       seam+delta*normal, tip, guides)
                return a+b
            slope = (excursion(h)-excursion(-h))/(2*h)
            contact[:, k] = np.maximum(0., slope*state['tension_N'][:, i])*fascia
            # Approximate the unloaded support ring from the volume-preserving
            # shaft and activation redistribution. Bound compression at 2 mm.
            stretch = np.maximum(.5, 1.+state['strain'][:, j])
            support = .0019+.022*(stretch**-.5-1.)-.0016*state['activation'][:, j]
            compression = .002*np.tanh(contact[:, k]/100.)
            slide[:, k] = scale*(fascia*support-compression)

        corrected = self.paths(joints, pose, trans, blades, slide)
        torque, state = self._recruit(corrected, fps, demand, fascia)
        state.update(lateral_slide_m=slide, predicted_contact_N=contact)
        return torque, state

    def _recruit(self, paths, fps, demand, fascia):
        strain, joint, muscle, arm = paths
```

## 12

```python
        # Evaluate pressure and its support displacement at the same
        # configuration. Keep the final residual when the iteration caps out.
        slide = np.zeros((len(pose), 2))
        for iteration in range(5):
            target, contact = self._lateral_support(joints, pose, state, fascia, slide)
            if iteration == 0:
                predicted = contact.copy()
            residual = target-slide
            if np.max(np.abs(residual)) < 1e-6 or iteration == 4:
                break
            slide = target
            paths = self.paths(joints, pose, trans, blades, slide)
            torque, state = self._recruit(paths, fps, demand, fascia)
        state.update(lateral_slide_m=slide, predicted_contact_N=predicted,
                     lateral_contact_N=contact, lateral_residual_m=residual)
        return torque, state

    def _lateral_support(self, joints, pose, state, fascia, displacement):
```

## 13

```python
            # Independent virtual work on the mid-tract shape, holding the
            # seam fixed. Pressure stiffens against an active vastus.
            gradient = (excursion(0., -h)-excursion(0., h))/(2*h)
            load[:, k] = fascia*np.maximum(0., gradient*state['tension_N'][:, i])
            stiffness = 100.*(1.+state['activation'][:, j])
            indentation[:, k] = scale*.002*np.tanh(load[:, k]/stiffness)
            # Approximate the unloaded
```

## 14

```python
            if correction or self.thigh_exe is None:
                break
            if __package__:
                from .tissue_view import tract_feedback
            else:
                from tissue_view import tract_feedback
            frames, _ = skeleton(joints, pose, trans, blades)
            prediction = dict(state, lateral_slide_m=slide, tract_load_N=load, tract_compression_m=depth)
            deficit, shift = tract_feedback(self.thigh_exe, frames, self.names, prediction, joints['crown'][1]/1.75)
            shift *= fascia
            if not shift.any():
                break
        if self.thigh_exe is not None:
            state.update(tract_deficit_m=deficit, tract_seam_shift_m=shift)
```

## 15

```python
        # Gait2392 ercspn_l/r is one actuator per side. Partition its
        # maximum isometric force by the bind cross-section estimates.
        for side in ('.L', '.R'):
            group = [self.names.index(base+side) for base in ('longissimus', 'iliocostalis', 'spinalis')]
            self.active_peak[group] = 2500.*self.peak[group]/self.peak[group].sum()
        centres = np.array(centres)
```

## 16

```python
        # Each branch starts at the lumbar level and continues through
        # its insertion level. Arms already include the force fractions.
        # Reuse the parent column for the first branch.
        muscle = muscle.copy()
        parent = np.r_[np.arange(len(self.names)), np.repeat(self.extensors, 2)]
        branch = np.column_stack((self.extensors,
                                  np.arange(len(self.names), len(parent)).reshape(-1, 2)))
        for i, columns in zip(self.extensors, branch):
            selection = muscle == i
            muscle[selection] = columns[np.cumsum(joint[selection] == 3)-1]
        effort = np.full(len(parent), 4.)
        effort[branch] = 4.*np.array(SPINE_SHARES)
        J = np.eye(22)[joint]
```

## 17

```python
        torque = project(passive[:, parent]+strength*activation)
        # Single-belly renderers consume the capacity-weighted average.
        regional = activation[:, branch]
        activation = activation[:, :len(self.names)].copy()
        activation[:, self.extensors] = regional @ SPINE_SHARES
        tension = passive+gain*activation
```

## 18

```python
def talar_travel(angle, scale):
    """Posterior pivot displacement during plantar flexion, in metres."""
    flex = np.clip(angle/.20, 0., 1.)
    return .006*scale*flex**2*(3-2*flex)


def seat_blade(
```

## 19

```python
            if a.startswith('knee.') and b.startswith('ankle.'):
                # Virtual work includes the moving talar pivot. Sample in
                # shin axes, then rotate the gradient to world axes.
                node = owner(b)
                h = 1e-5
                samples = spatial_samples(pose[:, node], h)
                travel = talar_travel(samples[:, 0], joints['crown'][1]/1.75)
                axis = joints[b]-travel[:, None]*np.array([0., 0., 1.])
                tip = axis+R.from_rotvec(samples).apply(y-axis)
                spans = np.linalg.norm(tip-x, axis=1).reshape(6, -1)
                grad = (spans[:3]-spans[3:]).T/(2*h)
                extension[:, i] += np.linalg.norm(end-start, axis=1)-np.linalg.norm(y-x)
                indices.append(node)
                fibres.append(i)
                arms.append(-np.einsum('nij,nj->ni', frames[a][:, :3, :3], grad))
                continue
            length = np.linalg.norm(end-start, axis=1)
            direction =
```
