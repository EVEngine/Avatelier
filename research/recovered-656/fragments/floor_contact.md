# floor_contact.py 相关代码片段

按修改记录中的出现顺序提取多行字符串。包含替换前后的片段、试验版本和同次编辑的其他文件片段，未必都属于标题文件。保留缩进，不可直接拼接执行。

## 1

```python
    if floor_parts is not None:
        if planted or ground is not None:
            raise ValueError("floor registration conflicts with fixed support or force plates")
        if __package__:
            from .floor_contact import register_floor
        else:
            from floor_contact import register_floor
        frames, _ = skeleton(joints, solved, root, blades)
        corrected = register_floor(floor_parts, frames, root, fps)
        diag['floor_lift_m'] = corrected[:,1]-root[:,1]
        diag['floor_shift_m'] = np.linalg.norm((corrected-root)[:,[0,2]], axis=1)
        root = corrected
```

## 2

```python
    # In a grounded turn, speed alone can misclassify a sliding support
    # foot as a swing foot. Use contralateral clearance as additional
    # evidence and smooth the pelvis more strongly during single support.
    stance = np.clip((mid[:, ::-1] - mid - .02)/.08, 0., 1.)
    stance = stance**2*(3.-2.*stance)
    trust += .5*stance
    confidence = stance.max(axis=1)
    duration = .025 + .012*(confidence[:-1] + confidence[1:])
    penalty = acceleration.T @ diags(duration**2) @ acceleration
```

## 3

```python
for h,d in [(.005,.09),(.01,.09),(.02,.09),(.04,.09),(.02,.13),(.04,.13)]:
 exec(open('tools/body/floor_contact.py').read().replace('.09**2',str(d)+'**2').replace('        delta = np.zeros_like(ankle)',"""
        damping = h**2 * acceleration.T @ diags(trust[1:-1])
        system += damping @ acceleration
        target -= damping @ (fps*np.diff(speed[:,k][:,[0,2]],axis=0))
        delta = np.zeros_like(ankle)"""))
```

## 4

```python
from scipy.ndimage import gaussian_filter1d
for h,d in [(.01,.09),(.02,.09),(.03,.09),(.04,.09),(.03,.12),(.04,.12)]:
 exec(open('tools/body/floor_contact.py').read().replace('.09**2',str(d)+'**2'))
 heights,_=sole_motion(parts,G,f)
 w=np.clip((heights[:,::-1]-heights-.01)/.075,0,1)
 U=Q.copy()
 U[:,7:9]+= (gaussian_filter1d(U[:,7:9],h*f,axis=0)-U[:,7:9])*gaussian_filter1d(w,.03*f,axis=0)[:,:,None]
 H,Y=skeleton(j,U,t,b)
 s=constrain(stabilize_support(parts,H,Y,U,f))
 print('max angle',np.rad2deg(np.linalg.norm(U-Q,axis=2).max()).round(2))
```

## 5

```python
def double_support(parts, frames, xyz, fps):
    """Estimate walking overlap without forces, in the initial +Z heading.

    Both soles retreat relative to the pelvis during a forward weight
    transfer. Fade out for short steps, elevated feet and turns because
    the stance fit uses the original sagittal plane.
    """
```

## 6

```python
        frames, xyz = skeleton(joints, solved, root, blades)
        shared = double_support(floor_parts, frames, xyz, fps)
        if shared.any():
            fit = StanceFit((joints, floor_parts))
            fitted, _, _ = fit.fit(solved, root, blades, fps, shared)
            solved = constrain(fitted)
            frames, _ = skeleton(joints, solved, root, blades)
        corrected = register_floor
```

## 7

```python
    if fitted_frames is not None:
        # The vertical stance fit also moves the heel horizontally. Keep
        # that motion out of the estimate of common horizontal slip.
        fitted_height, _ = sole_motion(parts, fitted_frames, fps)
        lift = floor_lift(fitted_height.min(1), root, acceleration)
    corrected = root.copy()
```

## 8

```python
def estimate_belt_speed(parts, frames, root, fps):
    """Estimate constant backward belt speed for straight, in-place gait.

    Require sustained alternating support and consistent backward motion
    on both sides. Short, turning or translating clips keep a fixed floor.
    """
    if (len(root) < fps or np.ptp(root[:, 2]) > .35
            or np.min(frames['pelvis'][:, 2, 2]) < .85):
        return 0.
    height, velocity = sole_motion(parts, frames, fps)
    gap = height[:-1, 1] - height[:-1, 0]
    stance = gap[np.abs(gap) > .025]
    if np.count_nonzero(np.diff(np.sign(stance))) < 2:
        return 0.
    estimates = []
    for k, sign in enumerate((1, -1)):
        samples = -velocity[sign*gap > .025, k, 2]
        if len(samples) < .25*fps:
            return 0.
        median = np.median(samples)
        if median < .35 or np.median(np.abs(samples - median)) > .25*median:
            return 0.
        estimates.append(median)
    if abs(estimates[0] - estimates[1]) > .2*min(estimates):
        return 0.
    return float(np.mean(estimates))


def floor_lift(low, root, acceleration, smoothing=.032):
```

## 9

```python
            if correct_roll and iteration == 3:
                # Reduce the remaining contact height difference without
                # another sagittal correction to the ankle trajectory.
                gap = points[:, 0, 1] - points[:, 1, 1]
                lever = jac[:, 0, 1]
                step = -gap*lever/(lever**2 + .1**2)
                angles[:, 1] += .5*gaussian_filter1d(step*shared, .025*fps)
            tilt = R.from_euler
```

## 10

```python
    if fitted_frames is not None:
        # Account for part of the velocity introduced by weight transfer.
        # Full compensation would pass rapid heel motion into the pelvis.
        fitted_height, fitted_speed = sole_motion(parts, fitted_frames, fps)
        speed = .5*(speed + fitted_speed)
    # In the belt frame
```

## 11

```python
    if registered:
        # On the second pass, both feet can carry load. Regularize
        # displacement more strongly to avoid chasing the next swing.
        confidence = np.exp(-(height/.015)**2)
        duration = .05
    else:
        confidence = support_confidence(height)
        duration = .12
    for k, side
```

## 12

```python
 
def restore_contact_roll(parts, before, after, xyz, pose, fps):
    """Compensate unequal vertical travel caused by horizontal leg IK."""
    from scipy.ndimage import gaussian_filter1d
    from scipy.spatial.transform import Rotation

    initial, _ = sole_motion(parts, before, fps)
    current, _ = sole_motion(parts, after, fps)
    # Relative heights are invariant under the common root translation.
    # Recover the old gap, closing a small fraction of any residual.
    gap = current[:, 1] - current[:, 0] - .9*(initial[:, 1] - initial[:, 0])
    span = xyz[:, 1, 0] - xyz[:, 2, 0]
    angle = gap*span/(span**2 + .03**2)
    trust = np.exp(-(initial.max(axis=1)/.02)**2)
    angle = gaussian_filter1d(np.clip(angle, -.06, .06)*trust, .018*fps)
    pelvis = Rotation.from_rotvec(pose[:, 0])
    rolled = Rotation.from_euler('z', angle[:, None])*pelvis
    result = pose.copy()
    result[:, 0] = rolled.as_rotvec()
    # Keep the thighs and lumbar segment oriented in world coordinates.
    compensation = rolled.inv()*pelvis
    for idx in (1, 2, 3):
        result[:, idx] = (compensation*Rotation.from_rotvec(pose[:, idx])).as_rotvec()
    return result
```

## 13

```python
        if fitted_frames is not None:
            registered, xyz = skeleton(joints, solved, corrected, blades)
            refined = constrain(stabilize_support(floor_parts, registered, xyz, solved, fps,
                                                  registered=True))
            moved, xyz = skeleton(joints, refined, root, blades)
            solved = constrain(restore_contact_roll(floor_parts, registered, moved, xyz, refined, fps))
            fitted_frames, _ = skeleton(joints, solved, root, blades)
            corrected = register_floor(floor_parts, frames, root, fps, fitted_frames)
        diag['floor_lift_m']
```

## 14

```python
            centres, _ = plantar_motion(floor_parts, fitted_frames, fps)
            for k, side in enumerate('LR'):
                for axis, label in ((0, 'x'), (2, 'z')):
                    diag[f'plantar_{side}_{label}_m'] = (centres[:, k, axis]
                                                       + corrected[:, axis] - root[:, axis])
        diag['floor_lift_m']
```

## 15

```python
    # Align pressure centres with load_clip's initial heading and origin.
    # The scoring code adds the display rig's bind pelvis translation.
    front = Rotation.from_rotvec(pose[0, 0]).apply([0., 0., 1.])
    align = Rotation.from_euler('y', -np.arctan2(front[0], front[2]))
    centres = []
    for side in 'lr':
        xyz = np.column_stack([np.interp(data['time'], plates['time'],
                                        plates[f'ground_force_{side}_p{axis}']) for axis in 'xyz'])
        centres.append(align.apply(xyz @ BASIS.T - trans[0])[:, [0, 2]])
    np.savez(output, scoring_cop_xz_m=np.stack(centres, axis=1),
```

## 16

```python
        # Export the same estimate for overground and treadmill replay.
        # Frames still use the pre-registration root in both cases.
        contact_frames = frames if fitted_frames is None else fitted_frames
        centres, _ = plantar_motion(floor_parts, contact_frames, fps)
        centres += (corrected - root)[:, None, :]
        for k, side in enumerate('LR'):
            for axis, label in ((0, 'x'), (2, 'z')):
                diag[f'plantar_{side}_{label}_m'] = centres[:, k, axis]
```

## 17

```python
        height, velocity = sole_motion(self.rig[1], frames, fps)
        with np.load(path) as data:
            loaded = data['grf_N'][:, :, 1] > 50
        velocity[:, :, 2] += diag['estimated_belt_m_s'][:-1, None]
        slip = np.linalg.norm(velocity[:, :, [0, 2]], axis=2)
        supported = slip[loaded[:-1] & loaded[1:]]
        self.assertLess(supported.mean(), .13)
        self.assertLess(supported.max(), .40)
        self.assertGreaterEqual(height.min(), -1e-9)
```

## 18

```python
        _rotate_leg(result, pose, frames, xyz, pelvis, k, delta, .14)
    return result


def _rotate_leg(result, pose, frames, xyz, pelvis, k, delta, limit):
    """Rotate about the hip and cancel the world rotation at the ankle."""
    from scipy.spatial.transform import Rotation

    side = 'LR'[k]
    ankle = xyz[:, 7+k]
```

## 19

```python
def refine_stance(parts, frames, xyz, pose, fps, belt_speed):
    """Share residual slip between hips after common pelvis registration."""
    from scipy.spatial.transform import Rotation

    height, speed = sole_motion(parts, frames, fps)
    _, plantar = plantar_motion(parts, frames, fps)
    # The lowest point can switch abruptly during roll. Include material
    # velocity from the surrounding pads without tracking the pressure centre.
    speed = .75*speed + .25*plantar
    speed[:, :, 2] += belt_speed
    mid = .5*(height[:-1]+height[1:])
    trust = np.exp(-(mid/.012)**2)/(1+(np.linalg.norm(speed, axis=2)/.65)**4)
    n = len(pose)
    velocity = fps*diags([-1., 1.], [0, 1], shape=(n-1, n))
    acceleration = fps**2*diags([1., -2., 1.], [0, 1, 2], shape=(n-2, n))
    # Regularize the displacement and acceleration of the correction.
    # The upstream fit has already smoothed the ankle trajectory itself.
    penalty = eye(n)/.12**2 + .027**2*(acceleration.T@acceleration)
    pelvis = Rotation.from_rotvec(pose[:, 0])
    result = pose.copy()
    for k in range(2):
        weight = trust[:, k]
        system = velocity.T@diags(weight)@velocity + penalty
        target = -velocity.T@(weight[:, None]*speed[:, k][:, [0, 2]])
        delta = np.zeros((n, 3))
        delta[:, [0, 2]] = spsolve(system.tocsc(), target)
        _rotate_leg(result, pose, frames, xyz, pelvis, k, delta, .04)
    return result


def restore_floor_height(parts, frames, root, fps):
    """Re-fit vertical support only, leaving horizontal alignment intact."""
    low = sole_motion(parts, frames, fps)[0].min(axis=1)
    n = len(root)
    acceleration = fps**2*diags([1., -2., 1.], [0, 1, 2], shape=(n-2, n))
    corrected = root.copy()
    corrected[:, 1] += floor_lift(low, root, acceleration, .031)
    return corrected
```

## 20

```python
        registered, xyz = skeleton(joints, solved, corrected, blades)
        refined = constrain(refine_stance(floor_parts, registered, xyz, solved, fps, belt))
        moved, xyz = skeleton(joints, refined, corrected, blades)
        solved = constrain(restore_contact_roll(floor_parts, registered, moved, xyz, refined, fps))
        moved, _ = skeleton(joints, solved, corrected, blades)
        corrected = restore_floor_height(floor_parts, moved, corrected, fps)
        fitted_frames, _ = skeleton(joints, solved, root, blades)
        # Export the same estimate
```

## 21

```python
        moved, xyz = skeleton(joints, solved, corrected, blades)
        solved, corrected = fit_pelvis_support(floor_parts, moved, xyz, solved, corrected, fps, belt)
        solved = constrain(solved)
        fitted_frames, _ = skeleton(joints, solved, root, blades)
        # Recheck the exact surfaces after finite rotations and joint limits.
        low = sole_motion(floor_parts, fitted_frames, fps)[0].min(axis=1)
        corrected[:, 1] = np.maximum(corrected[:, 1], root[:, 1]-low)
```

## 22

```python
    # When both feet approach the ground, fit their relative clearance
    # through roll without adding stiffness to common pelvis height.
    # The differential shift is twice the individual hip travel.
    paired = 4.*contact[:, 0]*contact[:, 1]
    roll_cost += diags(4.*paired)
    roll_target = 2.*paired*(height[:, 1]-height[:, 0])
    weight = contact
```

## 23

```python
        if not belt:
            shift = corrected-root
            corrected = anchor_double_stance(height+shift[:, 1:2],
                                             velocity+fps*np.diff(shift, axis=0)[:, None],
                                             corrected, fps)
        # Export the same estimate
```

## 24

```python
        def mass_centre(frames, points):
            centres, mass = segment_centres(joints, frames, points[:, :22], 70., payload)
            return np.average(centres, axis=1, weights=mass)

        reference, points = skeleton(joints, pose, trans, blades)
        clearance = sole_motion(floor_parts, reference, fps)[0]
        flight, arc = flight_path(mass_centre(reference, points), clearance, fps)
        diag['flight_weight'] = flight

        def release(frames, points, original, registered):
            if not flight.any():
                return registered
            free = original+arc-mass_centre(frames, points)
            return registered+flight[:, None]*(free-registered)

        def floor_support(frames, original, registered):
```

## 25

```python
        if flight.any():
            # Release stance rotations on the shortest arc, including turns.
            ids = [0, 1, 2, 3, 4, 5, 7, 8, 10, 11]
            stance = R.from_rotvec(solved[:, ids].reshape(-1, 3))
            free = R.from_rotvec(airborne[:, ids].reshape(-1, 3))
            delta = (free*stance.inv()).as_rotvec()*np.repeat(flight, len(ids))[:, None]
            solved[:, ids] = (R.from_rotvec(delta)*stance).as_rotvec().reshape(len(root), -1, 3)
        fitted_frames, points = skeleton(joints, solved, root, blades)
        corrected = release(fitted_frames, points, root, corrected)
        # Recheck
```

## 26

```python
    ballistic = np.clip(phase[1:-1]*2.-1., 0., 1.)**2
    weighted = accel.T@diags(ballistic*.08**4)
    cost += weighted@accel
    rhs = target.copy()
    rhs[:, 1] -= 9.81*(weighted@np.ones(n-2))
    result = spsolve((eye(n)+cost).tocsc(), rhs)
```

## 27

```python
    def ballistic(times, y):
        fit = np.polyfit(times, y, 2)
        return (-13. <= 2*fit[0] <= -6.5 and
                np.std(y-np.polyval(fit, times)) <= .009)

    for peak in find_peaks(centre[:, 1], distance=2*radius)[0]:
        if min(peak, len(weight)-1-peak) < .12*fps:
            continue
        window = slice(max(0, peak-radius), peak+radius+1)
        times = (np.arange(len(weight))[window]-peak)/fps
        y = centre[window, 1]
        delayed = False
        if not (clearance[peak] >= .04 and np.median(clearance[window]) >= .04
                and ballistic(times, y)):
            # A short hop off the forefoot can reach maximum foot
            # clearance after the mass centre has already begun to fall.
            # Require an isolated rise above both neighbouring stances
            # and downward curvature on the descent itself.
            if peak < radius or peak+2*radius >= len(weight):
                continue
            lift = clearance[peak:peak+radius+1]
            before = np.median(clearance[peak-radius:peak])
            after = np.median(clearance[peak+radius:peak+2*radius])
            if (clearance[peak] < .02 or max(before, after) > .055
                    or np.count_nonzero(lift > max(before, after)+.025) < .035*fps):
                continue
            window = slice(peak, peak+radius+1)
            times = np.arange(radius+1)/fps
            if not ballistic(times, centre[window, 1]):
                continue
            delayed = True
```

## 28

```python
        if delayed:
            # Match the local stance datum instead of treating the
            # retargeted skeleton's static offset as additional lift.
            datum = min(clearance[peak], before, after)
            arc[:, 1] -= datum
            gap -= datum
            gap[dt < 0.] = 0.
        # Smooth the transition through
```

## 29

```python
            # Release from the mass apex through the clearance peak.
            # Suppress unrelated rises outside the fitted descent.
            gap[(dt < 0.) | (dt > times[-1])] = 0.
            apex = np.searchsorted(dt, 0.)
            gap[apex:apex+len(lift)] = np.maximum.accumulate(
                gap[apex:apex+len(lift)][::-1])[::-1]
```

## 30

```python
    rate = np.diff(phase, prepend=phase[0])*fps
    transition = gaussian_filter1d(np.abs(rate), .038*fps, mode='constant')
    landing = gaussian_filter1d(np.maximum(-rate, 0.), .038*fps, mode='constant')
    # Spread deceleration over a longer interval on landing without
    # delaying release of the pushing foot at takeoff.
    duration = .030+.010*landing/np.maximum(transition, 1e-9)
```

## 31

```python
    # Keep damping through weight acceptance after the flight weight
    # has faded. Shift in seconds so the window follows the sample rate.
    frames = np.arange(n)
    tail = np.interp(frames-.075*fps, frames, landing, left=0.)
    duration += .010*tail/np.maximum(transition+tail, 1e-9)
    blend = np.minimum((transition+tail)/3., 1.)
```

## 32

```python
    if tail.any():
        # Keep tangential motion independent of vertical compliance.
        # Bias the supported centre towards the foot envelope so that
        # smoothing does not lift the accepting foot away from the floor.
        extra = blend*duration**4-takeoff
        cost += accel.T@diags(extra[1:-1])@accel
        rhs[:, 1] -= .008*np.minimum(tail/6., 1.)*(1.-phase)
        result[:, 1] = spsolve((eye(n)+cost).tocsc(), rhs[:, 1])
    below = result[:, 1] < floor_y
```
