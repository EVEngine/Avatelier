"""Retarget SMPL body and hand rotations onto Avatelier's rigid display bones."""
import argparse
from pathlib import Path
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation as R

if __package__:
    from .full_tracking import errors_deg, track
else:
    from full_tracking import errors_deg, track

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


def achilles_guides(side, heel, scale):
    """Shank guide, posterior heel guide and calcaneal insertion in bind space."""
    # Offsets from the original heel anchor, in mm. Terminate on the
    # posterior tuberosity, with room for the tendon above the insertion.
    sign = 1 if side == '.L' else -1
    return heel+scale*.001*np.array([[-sign, 129., -8.],
                                      [-3*sign, 30., -18.],
                                      [-3.5*sign, 8.32, -12.]])


def talar_travel(angle, scale):
    """Posterior pivot displacement during plantar flexion, in metres."""
    flex = np.clip(angle/.20, 0., 1.)
    return .006*scale*flex**2*(3-2*flex)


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
    # Wrap around the thorax before adjusting depth. A shortest-arc
    # correction alone cancels upward rotation during high elevation.
    yaw = np.arctan2(u[:,0], -u[:,2])-np.arctan2(v[:,0], -v[:,2])
    wrap = R.from_euler('y', np.clip(np.arctan2(np.sin(yaw), np.cos(yaw)), -.55, .55)[:,None])
    u = wrap.apply(u)
    axis = np.cross(u, v)
    sine = np.linalg.norm(axis, axis=1)
    angle = np.arctan2(sine, np.sum(u*v, axis=1))
    correction = R.from_rotvec(axis*(np.minimum(angle, .65)/np.maximum(sine, 1e-12))[:, None])
    relative = chest_inv @ blade[:, :3, :3]
    return pivot(blade, ac, relative.transpose(0, 2, 1) @ (correction*wrap).as_matrix() @ relative)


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


def lateral_guides(side, span):
    """Femoral offsets for the tensor and its iliotibial continuation."""
    mm = span / 70.
    axes = mm*np.array([[1 if side == '.L' else -1, 0, 0], [0, 0, 1]])
    tensor = np.array([[6, 5], [9, 9], [6, 13], [5, 15], [4, 9], [1, 2]])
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
    # Linear in both endpoints. The condylar guide stays fixed even when
    # the proximal junction slides independently in each frame.
    influence = 1.-knots
    influence[-2] = 0.
    return (tip + weights @ offsets - drape
            + (weights @ influence)[:, None]*(seam-tip)[..., None, :]
            + weights[:, -1, None]*(end-tip)[..., None, :])


def vastus_offsets(side, span):
    """Femur-local offsets in metres for the six lateral vastus stations."""
    sign = 1 if side == '.L' else -1
    # Reference distance between the two femoral attachments is 41.308 mm.
    return np.array([[8, 0, 0], [20, 0, 1], [32, 0, 4], [30, 0, 9],
                     [16, 0, 12], [2, 0, 4]]) * [sign, 1, 1] * (span / 41.308)


def skeleton(joints, pose, trans, blades=None):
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
        f['scapula'+tag] = pivot(collar, shoulder, R.from_euler('z', sign*blade).as_matrix())
        m = collar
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


def preview(path, parts, frames, reference, posed, ids):
    if __package__:
        from .full_visual import render
    else:
        from full_visual import render
    vertices, triangles, colors, offset = [], [], [], 0
    for _, owner, v, faces, color in parts:
        m = frames[owner][ids]
        vertices.append(v @ m[:, :3, :3].transpose(0, 2, 1) + m[:, None, :3, 3])
        triangles.append(faces + offset)
        colors.append(np.tile(color, (len(faces), 1)))
        offset += len(v)
    render(path, np.concatenate(vertices, axis=1), np.vstack(triangles), np.vstack(colors),
           reference[ids, :22], posed[ids, :22], frames=ids)


def run(obj, pose, fps, trans, output):
    if __package__:
        from .full_glb import export
    else:
        from full_glb import export
    output.mkdir(parents=True, exist_ok=True)
    joints, parts, credits = bind(obj)
    root = trans
    blades = None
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
        blades = np.deg2rad(np.column_stack([diag[side+'_blade_deg'] for side in 'LR']))
        np.savez_compressed(output/'motion.npz', local_rad=tracked, root_m=root, fps=fps, blades=blades)
    _, reference = skeleton(joints, pose, trans)
    frames, posed = skeleton(joints, tracked, root, blades)
    angles = errors_deg(pose, tracked)
    distances = np.linalg.norm(posed-reference, axis=2)*1000
    rms = np.sqrt(np.mean(angles**2, axis=0))
    with (output/'metrics.csv').open('w') as stream:
        print('joint,local_rms_deg,peak_deg,mean_position_mm,peak_position_mm', file=stream)
        for i, key in enumerate(JOINTS[:pose.shape[1]]):
            print(key, rms[i], angles[:, i].max(), distances[:, i].mean(), distances[:, i].max(),
                  sep=',', file=stream)
    print(len(parts), 'bones, max joint RMS', rms.max(), 'peak', angles.max(),
          'body mean mm', distances[:, :22].mean(), 'max mm', distances.max(), flush=True)
    ids = np.unique(np.linspace(0, len(pose)-1, 5).astype(int))
    preview(output/'skeleton.png', parts, frames, reference, posed, ids)
    export(output/'skeleton.glb', parts, frames, fps, credits)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--npz', type=Path)
    source.add_argument('--exercise', action='store_true')
    parser.add_argument('--exe', type=Path, default=Path('build/core/avatelier_motion'))
    parser.add_argument('--up', choices=['y', 'z'], default='z')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--dynamics', action='store_true', help='run bilateral controllers and whole-body loading')
    parser.add_argument('--payload', type=float, default=0., help='right hand load in kg for whole-body moments')
    parser.add_argument('--measured-ground', action='store_true', help='use registered gait_reference.py --grf data')
    parser.add_argument('--planted', action='store_true', help='fixed bilateral stance throughout external clip')
    parser.add_argument('--separate-hands', action='store_true',
                        help='infer wrist yaw for forward reaches with missing hand data')
    args = parser.parse_args()
    args.dynamics |= args.separate_hands
    if args.planted and (not args.npz or args.measured_ground):
        parser.error('--planted requires --npz without force plates')
    args.dynamics |= args.planted
    if args.measured_ground and (not args.npz or args.up != 'y' or args.payload):
        parser.error('measured ground requires --npz and --up y without an added load')
    args.dynamics |= args.measured_ground
    if args.payload and not args.dynamics:
        parser.error('--payload requires --dynamics')
    obj = subprocess.check_output([args.exe, '--bind-bones'], text=True)
    clip = exercise(bind(obj)[0]) if args.exercise else load_clip(args.npz, args.up)
    run(obj, *clip, args.output)
