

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


def stabilize_support(parts, frames, xyz, pose, fps, belt_speed=0.):
    """Reduce single-support slip with paired hip and ankle rotations.

    Only relative sole heights are needed. Use the instantaneous
    low point velocity rather than locking a single toe through a turn.
    """
    from scipy.ndimage import gaussian_filter1d
    from scipy.spatial.transform import Rotation

    height, speed = sole_motion(parts, frames, fps)
    speed[:, :, 2] += belt_speed
    n = len(pose)
    velocity = fps*diags([-1., 1.], [0, 1], shape=(n-1, n))
    acceleration = fps**2*diags([1., -2., 1.], [0, 1, 2], shape=(n-2, n))
    penalty = .022**2*(acceleration.T@acceleration)
    pelvis = Rotation.from_rotvec(pose[:,0])
    result = pose.copy()
    confidence = support_confidence(height)
    for k, side in enumerate(('L','R')):
        trust = confidence[:, k]
        if not trust.any():
            continue
        weight = .5*(trust[:-1]+trust[1:])
        # Penalize acceleration of the corrected ankle, not the correction
        # alone, so isolated position spikes are not carried into stance.
        system = velocity.T@diags(weight)@velocity + eye(n)/.12**2 + penalty
        ankle = xyz[:,7+k]
        target = -velocity.T@(weight[:,None]*speed[:,k][:,[0,2]]) - penalty@ankle[:,[0,2]]
        delta = np.zeros_like(ankle)
        delta[:,[0,2]] = spsolve(system.tocsc(), target)
        delta *= gaussian_filter1d(trust, .03*fps)[:,None]
        # Differential IK about the hip. Limit its excursion smoothly to
        # 0.14 rad and cancel the world rotation in the shin frame.
        arm = ankle-xyz[:,1+k]
        turn = np.cross(arm, delta)/np.maximum((arm*arm).sum(1,keepdims=True),1e-12)
        magnitude = np.linalg.norm(turn,axis=1,keepdims=True)
        turn *= .14*np.tanh(magnitude/.14)/np.maximum(magnitude,1e-12)
        correction = Rotation.from_rotvec(turn)
        shin = Rotation.from_matrix(frames['knee.'+side][:,:3,:3])
        hip = pelvis.inv()*correction*pelvis
        foot = shin.inv()*correction.inv()*shin
        result[:,1+k] = (hip*Rotation.from_rotvec(pose[:,1+k])).as_rotvec()
        result[:,7+k] = (foot*Rotation.from_rotvec(pose[:,7+k])).as_rotvec()
    return result


def plantar_motion(parts, frames, fps):
    """Return approximate support centres and local material velocities.

    These centres are meaningful only in stance. The regional weights and
    compliance length are heuristics, not a prediction of ground forces.
    """
    from scipy.ndimage import gaussian_filter1d

    centres, velocities = [], []
    for side in ('.L', '.R'):
        samples, areas, offsets = [], [], []
        for name, owner, vertices, *_ in parts:
            if not owner.endswith(side):
                continue
            region = name[:-2]
            if region == 'calcaneus':
                area = .55
            elif region == 'cuboid':
                area = .10
            elif region.startswith('metatarsal_'):
                area = .06
            elif region.startswith('toe_distal_'):
                area = .01
            else:
                continue
            # One representative plantar patch per bone. Mesh density
            # must not change how heavily a region contributes.
            bottom = vertices[:, 1].min()
            pad = vertices[vertices[:, 1] <= bottom + .004].mean(axis=0)
            m = frames[owner]
            samples.append(m[:, :3, :3] @ pad + m[:, :3, 3])
            areas.append(area)
            # Effective heel pad prominence relative to the forefoot.
            # This fitted offset biases load sharing only. It must not
            # move the rigid skeleton or change the collision envelope.
            offsets.append(.012 if region == 'calcaneus' else 0.)

        points = np.stack(samples, axis=1)
        surface = points[:, :, 1] - np.asarray(offsets)
        gap = surface - surface.min(axis=1, keepdims=True)
        weight = np.asarray(areas)*np.exp(-gap/.012)
        weight /= weight.sum(axis=1, keepdims=True)
        weight = gaussian_filter1d(weight, .04*fps, axis=0)
        centres.append(np.einsum('ij,ijk->ik', weight, points))
        # Differentiate each tracked patch before averaging. A shift in
        # pressure alone must not be treated as sliding across the floor.
        mid = .5*(weight[:-1] + weight[1:])
        velocities.append(fps*np.einsum('ij,ijk->ik', mid, np.diff(points, axis=0)))
    return np.stack(centres, axis=1), np.stack(velocities, axis=1)


def support_reactions(force, moment, points, centres, height, fps, diag):
    """Distribute an estimated ground wrench for kinematically grounded clips.

    Inputs are segment forces and moments about their own origins, before
    subtree accumulation. Unresolved force and torque remain at the pelvis.
    """
    from scipy.ndimage import gaussian_filter1d

    # Retain a small allowance for the missing sole tissue. Fade contact
    # out completely above 20 mm, including during unsupported intervals.
    contact = np.clip((.020 - height)/.010, 0., 1.)
    contact = contact**2*(3 - 2*contact)
    resultant = force.sum(axis=1)
    resultant[:, 1] = np.maximum(resultant[:, 1], 0.)
    # Limit shear to a friction cone and never supply tensile support.
    shear = np.linalg.norm(resultant[:, [0, 2]], axis=1)
    resultant[:, [0, 2]] *= np.minimum(1., .8*resultant[:, 1]/np.maximum(shear, 1e-9))[:, None]

    cop = centres.copy()
    cop[:, :, 1] = 0.
    # Minimize the unbalanced moment about the right support point.
    # Parallel reactions make the required left load fraction a scalar.
    residual = (moment + np.cross(points - cop[:, 1:2], force)).sum(axis=1)
    lever = np.cross(cop[:, 0] - cop[:, 1], resultant)
    regularizer = (.04*resultant[:, 1])**2
    numerator = (lever*residual).sum(axis=1) + .5*regularizer
    denominator = (lever*lever).sum(axis=1) + regularizer
    left = np.clip(numerator/np.maximum(denominator, 1e-9), 0., 1.)
    share = np.column_stack((left, 1-left))
    share = gaussian_filter1d(share*contact, .025*fps, axis=0)
    share = (share + 1e-6)*contact
    share /= np.maximum(share.sum(axis=1, keepdims=True), 1e-9)
    share *= contact.max(axis=1, keepdims=True)

    for k, side in enumerate('LR'):
        ankle, toe = 7+k, 10+k
        reaction = resultant*share[:, k, None]
        diag[f'ankle.{side}_ground_N'] = reaction[:, 1]
        # Follow the actual foot heading, including during a turn.
        axis = points[:, toe] - points[:, ankle]
        fraction = ((cop[:, k]-points[:, ankle])*axis).sum(axis=1)
        fraction /= np.maximum((axis*axis).sum(axis=1), 1e-9)
        distal = np.clip((fraction-.7)/.5, 0., 1.)
        for joint, ratio in ((ankle, 1-distal), (toe, distal)):
            load = reaction*ratio[:, None]
            force[:, joint] -= load
            moment[:, joint] -= np.cross(cop[:, k]-points[:, joint], load)
