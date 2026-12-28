"""Retarget SMPL body and hand rotations onto Avatelier's rigid display bones."""

import numpy as np
from scipy.spatial.transform import Rotation as R

BODY = ('pelvis hip.L hip.R lumbar knee.L knee.R chest ankle.L ankle.R upper_chest '
        'toe.L toe.R neck clavicle.L clavicle.R head shoulder.L shoulder.R '
        'elbow.L elbow.R wrist.L wrist.R').split()
HANDS = [f'{digit}{i}.{side}' for side in 'LR'
         for digit in ('index', 'middle', 'little', 'ring', 'thumb') for i in (1, 2, 3)]
JOINTS = BODY + HANDS + ['jaw']

def load_clip(path, up):
    with np.load(path, allow_pickle=False) as data:
        pose = data['poses']
        fps = float(data['mocap_framerate'] if 'mocap_framerate' in data else data['mocap_frame_rate'])
        trans = data['trans'] if 'trans' in data else np.zeros((len(pose), 3))
    if pose.ndim != 2 or pose.shape[1] not in (66, 156, 165) or len(pose) < 2 or not 1 <= fps <= 1000:
        raise ValueError('expected at least two frames of SMPL body, SMPL-H or SMPL-X')
    if trans.shape != (len(pose), 3) or not np.isfinite(trans).all():
        raise ValueError('expected root translations in metres')
    if pose.shape[1] == 165:  # keep the jaw after the hands, omit eyeballs
        pose = np.c_[pose[:, :66], pose[:, 75:], pose[:, 66:69]]
    pose = pose.astype(float).reshape(len(pose), -1, 3)
    # Preserve changes in heading and displacement, face the camera at frame 0.
    basis = R.from_euler('x', -90 if up == 'z' else 0, degrees=True)
    root = R.from_rotvec(pose[:, 0])
    front = (basis * root[0]).apply([0, 0, 1])
    basis = R.from_euler('y', -np.arctan2(front[0], front[2])) * basis
    pose[:, 0] = (basis * root).as_rotvec()
    return pose, fps, basis.apply(trans - trans[0])


def bind(obj):
    joints, parts, offset = {}, [], 1
    header, *blocks = obj.split('# frame ')
    credits = header.split('# joint ')[0]
    for row in header.split('# joint ')[1:]:
        key, *coords = row.split()
        joints[key] = np.array(coords, float)
    for block in blocks:
        owner, name, mesh = block.split('\n', 2)
        v, f = mesh.split('\nf ', 1)
        vertices = np.fromstring(v[2:].replace('\nv ', ' '), sep=' ').reshape(-1, 3)
        faces = np.fromstring(f.replace('\nf ', ' '), dtype=np.int32, sep=' ').reshape(-1, 3) - offset
        if faces.min() < 0 or faces.max() >= len(vertices):
            raise ValueError(name)
        offset += len(vertices)
        color = (44, 151, 152) if owner.endswith('.L') else (
            (224, 135, 62) if owner.endswith('.R') else (129, 150, 175))
        if name[2:] in ('talus.L', 'talus.R'):
            owner = name[2:]
        if name[2:] in ('mandible', 'lower_teeth'):
            owner = 'jaw'
        if name[2:] == 'mandible':
            # Midpoint of the left and right superior condylar landmarks.
            halves = [vertices[vertices[:, 0]*side > 0] for side in (-1, 1)]
            joints['jaw'] = np.mean([half[half[:, 1].argmax()] for half in halves], axis=0)
        parts.append((name[2:], owner, vertices, faces, color))
    # The exported ankle landmark lies at the top of the talus. Locate
    # the shared shin/foot pivot inside the trochlea in bind coordinates.
    # Calibration for the display rig, scaled with standing height.
    scale = joints['crown'][1]/1.75
    for side, sign in (('.L',1.),('.R',-1.)):
        joints['ankle'+side] += scale*np.array([-.008*sign,-.022,.014])
    return joints, parts, credits


def apply(m, p):
    return m[:, :3, :3] @ p + m[:, :3, 3]


def pivot(parent, p, rot):
    m = parent.copy()
    m[:, :3, :3] = parent[:, :3, :3] @ rot
    m[:, :3, 3] = apply(parent, p) - m[:, :3, :3] @ p
    return m


def talar_travel(angle, scale):
    """Posterior pivot displacement during plantar flexion, in metres."""
    flex = np.clip(angle/.20, 0., 1.)
    return .006*scale*flex**2*(3-2*flex)


# Right ST rotation vectors (degrees per 90 degrees of lift), estimated
# from Henninger 6a_PA. Reflect axial vectors for the opposite side.
AXES = np.array([[-22.71050026, 3.74707331, -23.21342650],
                 [-24.79914123, 2.44675529, -20.74690886],
                 [-27.74145163, 6.47020837, -14.22977952]])


# Relative right sternoclavicular rotation, in degrees. The two rows
# per plane multiply t and t squared. See girdle.py for the fit and split.
SC_COEFF = np.array([
    [[-7.05797,-15.78553,-13.68280],[-6.08162,9.78983,-2.99165]],
    [[-10.36487,-9.31232,-15.11138],[-5.92707,3.98471,.16077]],
    [[-12.93424,.02261,-10.12876],[-6.96286,-4.53979,-4.16836]],
])


def girdle_rotation(arm, elevation, sign):
    direction = sign*arm[:, :, 0]
    plane = np.degrees(np.arctan2(direction[:, 2], abs(direction[:, 0])))
    plane = np.clip(plane, 0, 90)
    axis = np.column_stack([np.interp(plane, [0, 35, 90], v) for v in AXES.T])
    angle = np.degrees(elevation)
    # At vertical the plane is indeterminate. Fade to the middle plane.
    weight = np.clip((180-angle)/45, 0, 1)
    axis = AXES[1]+(axis-AXES[1])*(weight*weight*(3-2*weight))[:,None]
    t = (angle-30)/90
    u = np.minimum(angle/30,1)
    # Cubic entry matches zero rest velocity and the measured slope at 30 degrees.
    t = np.where(angle<30, (u-1)*u**2/3, t)
    t = np.minimum(t,1)+.25*np.tanh(np.maximum(t-1,0)*4)
    mirror = np.array([1,-sign,-sign])
    base = R.from_rotvec(np.outer(u*u*(3-2*u),[13,0,8*sign]), degrees=True)
    blade = R.from_rotvec(axis*mirror*t[:,None],degrees=True)*base
    coeff = np.stack([np.interp(plane, [0,35,90], v)
                      for v in SC_COEFF.reshape(3,6).T],axis=1).reshape(-1,2,3)
    coeff = SC_COEFF[1]+(coeff-SC_COEFF[1])*(weight*weight*(3-2*weight))[:,None,None]
    relative = t[:,None]*(coeff[:,0]+t[:,None]*coeff[:,1])
    # Template registration relative to the sternum. Both ends move
    # rigidly together, including the axial roll of the clavicle.
    entry = u*u*(3-2*u)
    anchor = R.from_euler('YZ',np.outer(entry,[-sign*10,sign*4.5]),degrees=True)
    collar = R.from_rotvec(relative*mirror,degrees=True)*anchor
    return blade.as_matrix(), collar.as_matrix()


def forearm_frames(frame, elbow, wrist, twist, sign, scale):
    """Roll the radius around the radioulnar axis while keeping the wrist fixed."""
    d = wrist-elbow
    axis = sign*d/np.linalg.norm(d)
    swing = pivot(frame, elbow, R.from_rotvec(-twist[:,None]*axis).as_matrix())
    # Approximate joint centres for the display bones. Allow the axis to
    # migrate posteriorly in reverse roll to clear the bowed ulnar shaft.
    reverse = np.clip(-twist/np.deg2rad(70), 0., 1.)
    reverse = reverse*reverse*(3-2*reverse)
    head = scale*(np.array([sign*.011,-.006,.002])-reverse[:,None]*[0.,0.,.007])
    distal = scale*(np.array([-sign*.012,.003,.002])-reverse[:,None]*[0.,0.,.012])
    line = d+distal-head
    roll = R.from_rotvec((sign*twist/np.linalg.norm(line, axis=1))[:,None]*line)
    # Compensate the arc of the wrist centre with a small shared swing.
    tip = head+roll.apply(d-head)
    cross = np.cross(tip,d)
    length = np.linalg.norm(cross,axis=1)
    angle = np.arctan2(length,tip@d)
    correction = R.from_rotvec(cross*(angle/np.maximum(length,1e-15))[:,None])
    ulna = pivot(swing, elbow, correction.as_matrix())
    radius = pivot(ulna, wrist, roll.as_matrix())
    radius[:,:3,3] += apply(frame,wrist)-apply(radius,wrist)
    return ulna, radius


def patella_frame(hip, axis, rotation, roll):
    """Half-angle rotation and posterior glide about the condylar axis."""
    cap = pivot(hip, axis, R.from_rotvec(.5*rotation).as_matrix())
    cap[:, :3, 3] -= cap[:, :3, 2] * (.012*roll[:, None])
    return cap


def skeleton(joints, pose, trans, *, legacy=False):
    """Return bind-to-world transforms in metres and all source joint centres."""
    n, count, _ = pose.shape
    local = R.from_rotvec(pose.reshape(-1, 3)).as_matrix().reshape(n, count, 3, 3)
    root = np.tile(np.eye(4), (n, 1, 1))
    root[:, :3, 3] = trans
    f = {'pelvis': pivot(root, joints['pelvis'], local[:, 0])}

    def spine(base, end, keys, index):
        m = f[base]
        delta = R.from_rotvec(pose[:, index] / len(keys)).as_matrix()
        for i, key in enumerate(keys, 1):
            p = joints[base] + (joints[end] - joints[base]) * (i / len(keys))
            m = f[key] = pivot(m, p, delta)
        f[end] = m

    spine('pelvis', 'lumbar', [f'L{i}' for i in range(5, 0, -1)], 3)
    spine('lumbar', 'chest', [f'T{i}' for i in range(12, 6, -1)], 6)
    spine('chest', 'upper_chest', [f'T{i}' for i in range(6, 0, -1)], 9)
    f['neck'] = pivot(f['upper_chest'], joints['neck'], local[:, 12])
    f['C7'] = f['neck']
    spine('neck', 'head', [f'C{i}' for i in range(6, 0, -1)], 15)
    f['crown'] = f['head']
    f['jaw'] = pivot(f['head'], joints['jaw'], local[:, 52]) if count == 53 else f['head']
    chest = f['upper_chest']
    scale = joints['crown'][1] / 1.75
    for k, tag in enumerate(('.L', '.R')):
        sign = 1 - 2*k
        hip = f['hip'+tag] = pivot(f['pelvis'], joints['hip'+tag], local[:, 1+k])
        knee = joints['knee'+tag]
        # geometry.cpp bend_knee: condylar offset, tibial roll and patellar glide.
        axis = knee + scale*np.array([0., .020, -.006])
        roll = np.clip(pose[:, 4+k, 0]/np.deg2rad(120), 0, 1)**2 * scale
        shin = f['knee'+tag] = pivot(hip, axis, local[:, 4+k])
        shin[:, :3, 3] -= shin[:, :3, 1] * (.0016*roll[:, None])
        f['patella'+tag] = patella_frame(hip, axis, pose[:, 4+k], roll)
        foot = f['ankle'+tag] = pivot(shin, joints['ankle'+tag], local[:, 7+k])
        # The talar dome rolls under the tibia in plantar flexion.
        # Move the common pivot posteriorly over the first 0.2 rad.
        # For a local offset d the world translation is (shin-foot) @ d.
        travel = talar_travel(pose[:,7+k,0], scale)
        foot[:,:3,3] += travel[:,None]*(foot[:,:3,2]-shin[:,:3,2])
        # Share inversion and axial rotation with the subtalar joint.
        # Keep the calcaneus, forefoot and toes on the original foot frame.
        # The display talar head sits slightly inside the navicular at rest.
        head = joints['ankle'+tag] + scale*np.array([.006*sign,-.027,.021])
        relative = pose[:,7+k]*np.array([0.,-.15,-.25])
        talus = pivot(foot, head, R.from_rotvec(relative).as_matrix())
        clearance = scale*np.array([.001*sign,0.,-.002])
        talus[:,:3,3] += foot[:,:3,:3]@clearance
        f['talus'+tag] = talus
        f['toe'+tag] = pivot(foot, joints['toe'+tag], local[:, 10+k])
        for key in joints:
            if key.startswith('toe') and '_' in key and key.endswith(tag):
                f[key] = f['toe'+tag]

        # SMPL's clavicle rises toward the arm in its T bind. Keep the
        # calibration separate from the global arm orientation.
        cl = local[:, 13+k]
        collar = f['clavicle'+tag] = pivot(chest, joints['clavicle'+tag],
                                           cl @ R.from_euler('z', sign*.45).as_matrix())
        shoulder = joints['shoulder'+tag]
        arm = cl @ local[:, 16+k]
        elevation = np.arccos(np.clip(-sign*arm[:, 1, 0], -1, 1))
        blade = .32*np.maximum(0, elevation-.30)
        if legacy:
            f['scapula'+tag] = pivot(collar, shoulder, R.from_euler('z', sign*blade[:, None]).as_matrix())
            m = collar
        else:
            ac = shoulder + scale*np.array([-.011*sign, .020, -.018])
            rot, sc = girdle_rotation(arm, elevation, sign)
            # Retain the deviation of the source collar from the nominal
            # sweep (including shrug) without adding elevation twice.
            # The unsigned elevation folds adduction onto abduction. Blend
            # 40% toward signed lift below shoulder height. This template
            # weight keeps the blade close to the ribs through 0-30 deg adduction.
            inward = np.maximum(-arm[:,0,0], 0)
            fraction = inward / np.maximum(np.hypot(arm[:,0,0], arm[:,2,0]), 1e-8)
            low = np.clip((np.pi/2-elevation)/(np.pi/3), 0, 1)
            lift = elevation*(1-.8*fraction**2*low**2*(3-2*low))
            residual = cl @ R.from_euler("z", (sign*(.45-.15*lift))[:,None]).as_matrix()
            collar = f['clavicle'+tag] = pivot(chest, joints['clavicle'+tag], residual @ sc)
            m = f['scapula'+tag] = pivot(collar, ac,
                collar[:,:3,:3].transpose(0,2,1) @ chest[:,:3,:3] @ rot)
        for index, segment, child in [(18, 'shoulder', 'elbow'), (20, 'elbow', 'wrist'),
                                      (22, 'wrist', 'hand')]:
            p = joints[segment+tag]
            d = joints[child+tag] - p
            # Each segment has its own A-to-T bind correction, applied once.
            align = R.from_euler('z', np.arctan2(-sign*d[1], sign*d[0])).as_matrix()
            world = chest[:, :3, :3] @ arm @ align
            centre = apply(m, p)
            m = m.copy()
            m[:, :3, :3] = world
            m[:, :3, 3] = centre - world @ p
            f[segment+tag] = m
            if index < 22:
                arm = arm @ local[:, index+k]
        q = R.from_matrix(local[:, 18+k]).as_quat()
        twist = 2*np.arctan2(q[:, 0], q[:, 3])
        twist = np.arctan2(np.sin(twist), np.cos(twist))
        f['ulna'+tag], f['radius'+tag] = forearm_frames(
            f['elbow'+tag], joints['elbow'+tag], joints['wrist'+tag], twist, sign, scale)
        f['hand'+tag] = m
        for j in range(15):
            i = 15*k + j
            name = HANDS[i]
            if j % 3 == 0:
                finger = m
            if count >= 52:
                finger = pivot(finger, joints[name], align.T @ local[:, 22+i] @ align)
            f[name] = finger
    xyz = np.stack([apply(f[key], joints[key]) for key in JOINTS[:count]], axis=1)
    return f, xyz


def exercise(joints, fps=60):
    """Bilateral squat, overhead reach and trunk turn, with fixed ankle midpoint."""
    t = np.arange(6*fps+1)/fps
    pose = np.zeros((len(t), 52, 3))
    def pulse(centre):
        return .5+.5*np.cos(np.pi*np.clip((t-centre)/1.45, -1, 1))
    squat, reach, turn = (pulse(x) for x in (1.5, 3, 4.5))
    for j in (3, 6, 9):
        pose[:, j, 0] = .15*squat
        pose[:, j, 1] = .20*turn
    pose[:, 12, 0] = -.18*squat
    pose[:, 15, 1] = .35*turn
    for k, sign in enumerate((1, -1)):
        pose[:, 1+k, 0] = -1.05*squat
        pose[:, 4+k, 0] = 1.55*squat
        pose[:, 7+k, 0] = -.50*squat
        collar = -.45+.26*reach
        pose[:, 13+k, 2] = sign*collar
        pose[:, 16+k, 2] = sign*(-1.29+2.45*reach+.43*squat-collar)
        pose[:, 18+k, 1] = -sign*(.1+1.45*squat+.8*turn)
        pose[:, 20+k, 2] = -sign*.25*turn
        for digit in range(4):
            pose[:, 22+k*15+3*digit:25+k*15+3*digit, 2] = -sign*turn[:, None]*[.7, 1., .5]
    _, xyz = skeleton(joints, pose, np.zeros((len(t), 3)))
    midpoint = xyz[:, 7:9].mean(axis=1)
    return pose, fps, midpoint[0]-midpoint
