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


def loads(joints, pose, fps, trans, planted=False, kg=70., payload=0.):
    """Return required world moments, subtree scalar inertia and diagnostics.

    A right-hand payload is a point mass at the hand. Positive Y is up.
    With no specified support, the pelvis carries the unresolved base wrench.
    """
    if not np.isfinite(kg+payload) or kg <= 0 or payload < 0:
        raise ValueError('invalid masses')
    f, xyz = skeleton(joints, pose, trans)
    p = xyz[:, :22].copy()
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
    # Smooth differentiation noise before computing m(a-g) on each segment.
    smooth = gaussian_filter1d(com, .04*fps, axis=0, mode='nearest')
    acc = np.gradient(np.gradient(smooth, axis=0), axis=0)*fps**2
    force = (acc+[0.,9.81,0.])*mass[None,:,None]
    moment = np.cross(com-p, force)
    centre = (com*mass[None,:,None]).sum(axis=1)/mass.sum()
    diag = {'com_'+axis+'_m':centre[:, i] for i, axis in enumerate('xyz')}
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
        diag['support_error_mm'] = 1000*np.hypot(x-np.clip(x, feet[:,1,0], feet[:,0,0]),
            z-np.clip(z, feet[:,:,2].mean(axis=1)-.065, feet[:,:,2].mean(axis=1)+.17))
        total[:, 1] = normal
        total[normal == 0] = 0
        for k, share in enumerate((left, 1-left)):
            cop = feet[:, k].copy()
            cop[:, 1] = floor
            cop[:, 2] += np.clip(z-cop[:, 2], -.065, .17)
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
        drive, values = model.solve(drive, fps, build)
        diag.update(values)
    # Re-evaluate moment arms on the corrected skeleton. A second pass
    # updates the same reference, without adding the load twice.
    solved = drive
    for _ in range(2):
        moments, inertia, _ = loads(joints, solved, fps, trans, planted, payload=payload)
        solved = respond(drive, fps, moments, inertia)
    root = trans.copy()
    if planted:
        _, xyz = skeleton(joints, solved, root)
        feet = xyz[:, 7:9]
        root += (feet[0]-feet).mean(axis=1)
        diag['ankle_drift_mm'] = 1000*np.linalg.norm(feet+root[:,None]-trans[:,None]-feet[0],axis=2).max(axis=1)
    moments, _, balance = loads(joints, solved, fps, root, planted, payload=payload)
    diag.update(balance)
    for i, key in enumerate(BODY):
        diag[key+'_moment_Nm'] = np.linalg.norm(moments[:, i], axis=1)
    return solved, root, diag
