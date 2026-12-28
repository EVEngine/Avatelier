"""Offline point-mass inverse dynamics and compliant whole-body tracking."""
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation as R

if __package__:
    from .full_body import BODY, apply, skeleton, track
else:
    from full_body import BODY, apply, skeleton, track

# SMPL parent order. Segment mass fractions sum to 1, including both sides.
PARENT = (-1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9, 12, 13, 14, 16, 17, 18, 19)
MASS = np.array([.15, .10, .10, .10, .0465, .0465, .09, .012, .012, .14, .0025,
                 .0025, .015, .01, .01, .063, .028, .028, .016, .016, .006, .006])
# Effective angular compliance parameters for tracking residuals (Nm/rad).
STIFFNESS = np.array([1800, 900, 900, 900, 700, 700, 800, 450, 450, 600, 65, 65,
                      130, 230, 230, 90, 260, 260, 100, 100, 24, 24])
CAPACITY = np.array([300, 210, 210, 240, 185, 185, 175, 150, 150, 130, 35, 35,
                     40, 55, 55, 30, 95, 95, 55, 55, 12, 12])
# Default bind skeleton, posterior heel and conservative distal contact (m).
HEEL, TOE = -.045, .17
# Broad rotation-vector envelopes in the source basis, not clinical ROM.
LIMITS = {'lumbar': ([-40,-40,-40], [60,40,40]), 'chest': ([-35]*3, [45,35,35]),
          'upper_chest': ([-35]*3, [45,35,35]), 'neck': ([-50,-80,-50], [60,80,50]),
          'head': ([-45,-70,-40], [50,70,40]), 'knee': ([-6,-35,-22], [145,35,22]),
          'ankle': ([-40,-35,-40], [55,35,40]), 'toe': ([-75,-20,-20], [50,20,20]),
          'wrist': ([-100,-90,-90], [100,90,90]), 'hip': ([-140,-85,-85], [45,85,85])}


def constrain(pose):
    out = pose.copy()
    for i, key in enumerate(BODY):
        limits = LIMITS.get(key.split('.')[0])
        if limits:
            out[:, i] = np.clip(out[:, i], *np.deg2rad(limits))
    return out


def segment_centres(joints, f, p, kg, payload):
    com = p.copy()
    for i, end in [(0,3), (1,4), (2,5), (3,6), (4,7), (5,8), (6,9), (7,10), (8,11),
                   (9,12), (12,15), (13,16), (14,17), (16,18), (17,19), (18,20), (19,21)]:
        com[:, i] += (p[:, end]-p[:, i])*(.43 if i in (1,2,4,5,16,17,18,19) else .5)
    com[:, 15] = .5*(p[:, 15]+apply(f['head'], joints['crown']))
    for i, tag in enumerate(('.L', '.R')):
        hand = apply(f['hand'+tag], joints['hand'+tag])
        com[:, 20+i] = .5*(p[:, 20+i]+hand)
        com[:, 10+i] = apply(f['toe'+tag], joints['toe'+tag]+[0., 0., .03])
    mass = MASS*kg
    if payload:
        com[:, 21] = (mass[21]*com[:, 21]+payload*hand)/(mass[21]+payload)
        mass[21] += payload
    return com, mass


def loads(joints, pose, fps, trans, planted=False, kg=70., payload=0., blades=None, ground=None, support=None):
    """Return required world moments, subtree scalar inertia and diagnostics.

    A right-hand payload is a point mass at the hand. Positive Y is up.
    With no specified support, the pelvis carries the unresolved base wrench.
    """
    if not np.isfinite(kg+payload) or kg <= 0 or payload < 0:
        raise ValueError('invalid masses')
    f, xyz = skeleton(joints, pose, trans, blades)
    p = xyz[:, :22].copy()
    com, mass = segment_centres(joints, f, p, ground.mass if ground is not None else kg, payload)
    # Smooth differentiation noise before computing m(a-g) on each segment.
    smooth = gaussian_filter1d(com, .04*fps, axis=0, mode='nearest')
    acc = np.gradient(np.gradient(smooth, axis=0), axis=0)*fps**2
    force = (acc+[0.,9.81,0.])*mass[None,:,None]
    moment = np.cross(com-p, force)
    centre = (com*mass[None,:,None]).sum(axis=1)/mass.sum()
    diag = {'com_'+axis+'_m':centre[:, i] for i, axis in enumerate('xyz')}
    if support is not None:
        if planted or ground is not None:
            raise ValueError('inferred contact requires a single support model')
        if __package__:
            from .floor_contact import support_reactions
        else:
            from floor_contact import support_reactions
        support_reactions(force, moment, p, *support, fps, diag)
    if ground is not None:
        if planted:
            raise ValueError('cannot combine measured and estimated support')
        ground.reactions(force, moment, p, diag)
    if planted:
        # Sample the required zero moment point against a two-foot support
        # rectangle. Clamp to the sole and leave excess wrench at the root.
        feet = p[:, 7:9]
        floor = feet[0,:,1].mean()-joints['ankle.L'][1]
        total = force.sum(axis=1)
        torque = np.cross(com, force).sum(axis=1)
        normal = np.maximum(0., total[:, 1])
        x = (torque[:, 2]+floor*total[:, 0])/np.maximum(1., normal)
        z = (floor*total[:, 2]-torque[:, 0])/np.maximum(1., normal)
        span = feet[:, 0, 0]-feet[:, 1, 0]
        if np.any(span < .02):
            raise ValueError('double support requires feet apart and facing forward')
        left = np.clip((x-feet[:, 1, 0])/span, 0., 1.)
        diag['required_z_m'] = z
        diag['support_error_mm'] = 1000*np.hypot(x-np.clip(x, feet[:,1,0], feet[:,0,0]),
            z-np.clip(z, feet[:,:,2].mean(axis=1)+HEEL, feet[:,:,2].mean(axis=1)+TOE))
        total[:, 1] = normal
        total[normal == 0] = 0
        for k, share in enumerate((left, 1-left)):
            cop = feet[:, k].copy()
            cop[:, 1] = floor
            cop[:, 2] += np.clip(z-cop[:, 2], HEEL, TOE)
            reaction = total*share[:, None]
            diag[BODY[7+k]+'_ground_N'] = reaction[:, 1]
            # Route the distal fraction through the toes.
            distal = np.clip((cop[:, 2]-feet[:, k, 2]-.10)/.07, 0., 1.)
            for i, fraction in ((7+k, 1-distal), (10+k, distal)):
                contact = reaction*fraction[:, None]
                force[:, i] -= contact
                moment[:, i] -= np.cross(cop-p[:, i], contact)
    inertia = np.zeros(p.shape[:2])
    for i in reversed(range(22)):
        if i:
            parent = PARENT[i]
            moment[:, parent] += moment[:, i]+np.cross(p[:, i]-p[:, parent], force[:, i])
            force[:, parent] += force[:, i]
        j = i
        while j >= 0:
            inertia[:, j] += mass[i]*(np.sum((com[:, i]-p[:, j])**2, axis=1)+.025**2)
            j = PARENT[j]
    diag['base_force_N'] = np.linalg.norm(force[:,0], axis=1)
    return moment, inertia, diag


def respond(pose, fps, moments, inertia):
    """Implicit damped rotational response about the motor trajectory."""
    # Limit feedforward effort. The small uncompensated fraction and any
    # overload deflect the joints, including those proximal to a payload.
    size = np.linalg.norm(moments, axis=-1)
    effort = np.minimum(.96, CAPACITY/np.maximum(size, 1e-10))
    residual = moments*(effort[...,None]-1)
    rotations = R.from_rotvec(pose[:, :22].reshape(-1,3)).as_matrix().reshape(len(pose),22,3,3)
    world = rotations.copy()
    for i in range(1,22):
        parent = world[:, PARENT[i]]
        world[:, i] = parent @ rotations[:, i]
        residual[:, i] = np.einsum('nji,nj->ni', parent, residual[:, i])
    dt = 1/fps
    angle = np.zeros_like(residual)
    k = STIFFNESS[:, None]
    speed = np.zeros_like(angle[0])
    angle[0] = residual[0]/k
    for i in range(1,len(pose)):
        m = inertia[i,:,None]
        damping = 2*np.sqrt(m*k)
        speed = (m*speed + dt*(residual[i]-k*angle[i-1]))/(m+dt*damping+dt**2*k)
        angle[i] = angle[i-1]+dt*speed
    out = pose.copy()
    adjusted = R.from_rotvec(angle.reshape(-1,3))*R.from_rotvec(pose[:,:22].reshape(-1,3))
    out[:, :22] = adjusted.as_rotvec().reshape(-1,22,3)
    return constrain(out)


def separate_hands(joints, parts, pose, trans, blades, fps):
    """Fill missing wrist motion for forward reaches with uncrossed forearms."""
    from scipy.spatial import ConvexHull
    if pose.shape[1] != 22:
        raise ValueError('hand clearance requires an open-hand body clip')
    f, x = skeleton(joints, pose, trans, blades)
    hands = []
    for k, side in enumerate(('.L', '.R')):
        vertices = np.vstack([v for _, key, v, *_ in parts if key.endswith(side)
                              and key.split('.')[0].rstrip('123') in
                              ('wrist','index','middle','ring','little','thumb')])
        hull = vertices[ConvexHull(vertices).vertices]-joints['wrist'+side]
        hands.append(f['wrist'+side][:,:3,:3] @ hull.T)
    # Separate along a fixed oblique plane during a reach, keeping the
    # higher wrist above the other. Avoid flipping the normal mid-contact.
    delta = x[:,20]-x[:,21]
    near = np.linalg.norm(delta, axis=1)<.32
    height = np.median(delta[near,1]) if near.any() else 0.
    angle = np.arctan2(height, .015)
    normal = np.array([np.cos(angle), np.sin(angle), 0.])
    axis = np.cross([0.,0.,1.], normal)
    offsets = [normal @ h for h in hands]
    def gap(theta):
        c, s = np.cos(theta)[:,None], np.sin(theta)[:,None]
        return (delta @ normal +
                sum(((1-2*k)*c*offsets[k]+s*h[:,2]).min(axis=1) for k,h in enumerate(hands)))
    lo = np.zeros(len(pose))
    hi = np.full(len(pose), np.radians(24))
    lateral = delta[:,0]+hands[0][:,0].min(1)-hands[1][:,0].max(1)
    active = (lateral < .035) & (gap(lo)<.016) & (gap(hi)>gap(lo)) & (x[:,20,0]>x[:,21,0])
    for _ in range(12):
        mid = (lo+hi)/2
        close = gap(mid)<.016
        lo, hi = np.where(close,mid,lo), np.where(close,hi,mid)
    weight = np.clip((.035-lateral)/.025, 0., 1.)
    yaw = gaussian_filter1d(np.where(active,hi*weight,0.), .04*fps)
    # Share residual clearance with the shoulder only when wrist travel
    # is exhausted. Estimate the combined lever from forward reach.
    reach = (x[:,20:22,2]-x[:,16:18,2]).sum(axis=1)
    residual = np.maximum(.013-gap(yaw), 0.)
    share = np.where(active & (reach>.35), residual/np.maximum(.35, reach), 0.)
    assist = gaussian_filter1d(np.minimum(share*weight, np.radians(3.)), .045*fps)
    out = pose.copy()
    for k, side in enumerate(('.L', '.R')):
        sign = 1-2*k
        d = joints['hand'+side]-joints['wrist'+side]
        align = R.from_euler('z', np.arctan2(-sign*d[1], sign*d[0]))
        world = R.from_matrix(f['wrist'+side][:,:3,:3])*align.inv()
        turn = R.from_rotvec((sign*yaw)[:,None]*axis)
        out[:,20+k] = (R.from_rotvec(pose[:,20+k])*world.inv()*turn*world).as_rotvec()
        arm = (R.from_matrix(f['upper_chest'][:,:3,:3])*R.from_rotvec(pose[:,13+k])
               *R.from_rotvec(pose[:,16+k]))
        lift = R.from_rotvec((sign*assist)[:,None]*axis)
        out[:,16+k] = (R.from_rotvec(pose[:,16+k])*arm.inv()*lift*arm).as_rotvec()
    return out, np.degrees(yaw), np.degrees(assist)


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
        # Project all foot frames onto one planted yaw. Maximizing the
        # summed rotation trace minimizes chordal residuals without an
        # Euler wrap or dependence on an atypical first sample.
        m = f[BODY[7+i]][:,:3,:3].mean(axis=0)
        flat = R.from_euler('y', np.arctan2(m[0,2]-m[2,0], m[0,0]+m[2,2]))
        out[:,7+i] = (shin.inv()*flat).as_rotvec()
        out[:,10+i] = 0
    return out, root


def balance_stance(joints, pose, fps, trans, payload, blades, fixed=None):
    """Offline ankle strategy for forward-facing, double-planted exercises."""
    from scipy.linalg import solve_banded
    solved, root = pose.copy(), trans.copy()
    f, xyz = skeleton(joints, pose, trans, blades)
    anchors = xyz[0, 7:9]
    targets = [R.from_matrix(f[key][0, :3, :3]) for key in ('ankle.L','ankle.R')]
    total = np.zeros(len(pose))
    for iteration in range(6):
        # Rotate the leg chain about the ankle midpoint, then preserve the
        # planted foot orientation by expressing it in the new shin frame.
        for i in range(2):
            shin = R.from_matrix(f[BODY[4+i]][:, :3, :3])
            solved[:, 7+i] = (shin.inv()*targets[i]).as_rotvec()
        root += (anchors-xyz[:, 7:9]).mean(axis=1)
        _, _, d = loads(joints, solved, fps, root, True, payload=payload, blades=blades)
        z = d['required_z_m']-anchors[:,2].mean()
        error = np.clip(z, HEEL+.004, TOE-.004)-z
        if iteration == 5 or np.max(np.abs(error)) < .0001:
            break
        # Linear inverted pendulum preview: zmp = z - h/g * z''.
        # Neumann endpoint conditions avoid abrupt start and stop motions.
        height = np.maximum(.35, d['com_y_m']-anchors[:,1].mean())
        c = d['com_y_m']*fps**2/9.81
        band = np.zeros((3, len(c)))
        band[0,1:], band[2,:-1] = -c[:-1], -c[1:]
        band[1] = 1+2*c
        band[1,[0,-1]] -= c[[0,-1]]
        step = solve_banded((1,1), band, .8*error)/height
        correction = np.clip(total+step, -.14, .14)-total
        total += correction
        # Share the sagittal correction across the leg chain. A deeper
        # thigh rotation is cancelled at the knee to limit ankle deviation.
        tilt = R.from_euler('x', .78*correction[:, None])
        solved[:, 0] = (tilt*R.from_rotvec(solved[:, 0])).as_rotvec()
        share = R.from_euler('x', .6*correction[:, None])
        for side in (0, 1):
            solved[:, 1+side] = (R.from_rotvec(solved[:, 1+side])*share).as_rotvec()
            solved[:, 4+side] = (share.inv()*R.from_rotvec(solved[:, 4+side])).as_rotvec()
        if fixed is not None:
            solved, root = plant_feet(joints, solved, root, blades, fixed)
        f, xyz = skeleton(joints, solved, root, blades)
    drift = np.linalg.norm(xyz[:, 7:9]-xyz[:, 7:9].mean(axis=1,keepdims=True)
                           - (anchors-anchors.mean(axis=0)), axis=2)
    return solved, root, {'ankle_drift_mm': 1000*drift.max(axis=1),
                          'balance_pitch_deg': np.degrees(total)}


def solve(joints, pose, fps, trans, build, planted=False, payload=0.):
    """Use the local controllers as motor trajectories, then solve load deflection."""
    if __package__:
        from . import core_hip, core_shoulder, core_elbow
    else:
        import core_hip, core_shoulder, core_elbow
    if len(pose) < 2:
        raise ValueError('at least two samples required')
    drive = constrain(track(pose, fps))
    diag = {}
    for model in (core_hip, core_shoulder, core_elbow):
        drive, values = model.solve(drive, fps, build, **({} if model is core_hip else dict(payload=payload)))
        diag.update(values)
    blades = np.deg2rad(np.column_stack([diag[side+'_blade_deg'] for side in 'LR']))
    # Re-evaluate moment arms on the corrected skeleton. A second pass
    # updates the same reference, without adding the load twice.
    if hand_parts is not None:
        drive, diag['wrist_clearance_deg'], diag['shoulder_clearance_deg'] = separate_hands(
            joints, hand_parts, drive, trans, blades, fps)
    fixed = None
    if lock_feet:
        if not planted or ground is not None:
            raise ValueError('fixed feet require double support without force plates')
        fixed = skeleton(joints, pose[:1], trans[:1])[1][0,7:9].copy()
        fixed[:,1] = joints['ankle.L'][1]
    solved = drive
    for _ in range(2):
        aligned, origin = (solved, trans) if ground is None else ground.register(solved, trans, blades, fps)
        if fixed is not None:
            aligned, origin = plant_feet(joints, aligned, origin, blades, fixed)
        moments, inertia, reactions = loads(joints, aligned, fps, origin, planted, payload=payload, blades=blades, ground=ground)
        if support is not None:
            # An estimated support wrench can exceed motor capacity when
            # registration accelerates abruptly. Keep the full residual for
            # reporting, but restrict feedback to the compliant regime.
            size = np.linalg.norm(moments, axis=-1)
            moments *= np.minimum(1., CAPACITY / np.maximum(size, 1e-10))[..., None]
            # The free base has no parent actuator to react against.
            moments[:, 0] = 0.
            # A loaded leg is constrained by the floor. Attenuate the
            # free-chain deflection continuously with its vertical reaction.
            for k, side in enumerate('LR'):
                load = reactions[f'ankle.{side}_ground_N']
                compliance = 1 / (1 + load / (70 * 9.81 / 2))
                moments[:, [1+k, 4+k, 7+k, 10+k]] *= compliance[:, None, None]
        solved = respond(drive, fps, moments, inertia)
    solved, root = (solved, trans.copy()) if ground is None else ground.register(solved, trans, blades, fps)
    if planted:
        if fixed is not None:
            solved, root = plant_feet(joints, solved, root, blades, fixed)
        solved, root, stance = balance_stance(joints, solved, fps, root, payload, blades, fixed)
        diag.update(stance)
    moments, _, balance = loads(joints, solved, fps, root, planted, payload=payload,
                                blades=blades, ground=ground, support=support)
    diag.update(balance)
    for i, key in enumerate(BODY):
        diag[key+'_moment_Nm'] = np.linalg.norm(moments[:, i], axis=1)
    return solved, root, diag
