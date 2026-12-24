"""Retarget SMPL body and hand rotations onto Avatelier's rigid display bones."""
import argparse
from pathlib import Path
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation as R

from full_tracking import errors_deg, track

BODY = ('pelvis hip.L hip.R lumbar knee.L knee.R chest ankle.L ankle.R upper_chest '
        'toe.L toe.R neck clavicle.L clavicle.R head shoulder.L shoulder.R '
        'elbow.L elbow.R wrist.L wrist.R').split()
HANDS = [f'{digit}{i}.{side}' for side in 'LR'
         for digit in ('index', 'middle', 'little', 'ring', 'thumb') for i in (1, 2, 3)]


def load_clip(path, up):
    with np.load(path, allow_pickle=False) as data:
        pose = data['poses']
        fps = float(data['mocap_framerate'] if 'mocap_framerate' in data else data['mocap_frame_rate'])
        trans = data['trans'] if 'trans' in data else np.zeros((len(pose), 3))
    if pose.ndim != 2 or pose.shape[1] not in (66, 156, 165) or len(pose) < 2 or not 1 <= fps <= 1000:
        raise ValueError('expected at least two frames of SMPL body, SMPL-H or SMPL-X')
    if trans.shape != (len(pose), 3) or not np.isfinite(trans).all():
        raise ValueError('expected root translations in metres')
    if pose.shape[1] == 165:  # omit jaw and eyeballs
        pose = np.c_[pose[:, :66], pose[:, 75:]]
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
        parts.append((name[2:], owner, vertices, faces, color))
    return joints, parts, credits


def apply(m, p):
    return m[:, :3, :3] @ p + m[:, :3, 3]


def pivot(parent, p, rot):
    m = parent.copy()
    m[:, :3, :3] = parent[:, :3, :3] @ rot
    m[:, :3, 3] = apply(parent, p) - m[:, :3, :3] @ p
    return m


def skeleton(joints, pose, trans):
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
    chest = f['upper_chest']
    for k, tag in enumerate(('.L', '.R')):
        sign = 1 - 2*k
        hip = f['hip'+tag] = pivot(f['pelvis'], joints['hip'+tag], local[:, 1+k])
        knee = joints['knee'+tag]
        shin = f['knee'+tag] = pivot(hip, knee, local[:, 4+k])
        f['patella'+tag] = pivot(hip, knee, R.from_rotvec(.55*pose[:, 4+k]).as_matrix())
        foot = f['ankle'+tag] = pivot(shin, joints['ankle'+tag], local[:, 7+k])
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
        f['ulna'+tag] = f['radius'+tag] = f['elbow'+tag]
        f['hand'+tag] = m
        for j in range(15):
            i = 15*k + j
            name = HANDS[i]
            if j % 3 == 0:
                finger = m
            if count == 52:
                finger = pivot(finger, joints[name], align.T @ local[:, 22+i] @ align)
            f[name] = finger
    xyz = np.stack([apply(f[key], joints[key]) for key in (BODY+HANDS)[:count]], axis=1)
    return f, xyz


def preview(path, parts, frames, reference, posed, ids):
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
    from full_glb import export
    output.mkdir(parents=True, exist_ok=True)
    joints, parts, credits = bind(obj)
    tracked = track(pose, fps)
    _, reference = skeleton(joints, pose, trans)
    frames, posed = skeleton(joints, tracked, trans)
    angles = errors_deg(pose, tracked)
    distances = np.linalg.norm(posed-reference, axis=2)*1000
    rms = np.sqrt(np.mean(angles**2, axis=0))
    with (output/'metrics.csv').open('w') as stream:
        print('joint,local_rms_deg,peak_deg,mean_position_mm,peak_position_mm', file=stream)
        for i, key in enumerate((BODY+HANDS)[:pose.shape[1]]):
            print(key, rms[i], angles[:, i].max(), distances[:, i].mean(), distances[:, i].max(),
                  sep=',', file=stream)
    print(len(parts), 'bones, max joint RMS', rms.max(), 'peak', angles.max(),
          'body mean mm', distances[:, :22].mean(), 'max mm', distances.max(), flush=True)
    ids = np.unique(np.linspace(0, len(pose)-1, 5).astype(int))
    preview(output/'skeleton.png', parts, frames, reference, posed, ids)
    export(output/'skeleton.glb', parts, frames, fps, credits)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--npz', type=Path, required=True)
    parser.add_argument('--exe', type=Path, default=Path('build/core/avatelier_motion'))
    parser.add_argument('--up', choices=['y', 'z'], default='z')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    clip = load_clip(args.npz, args.up)
    obj = subprocess.check_output([args.exe, '--bind-bones'], text=True)
    run(obj, *clip, args.output)
