"""Convert Stanford OpenCap's exampleSquat IK to Y-up Avatelier local rotations."""
import argparse
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.signal import butter, sosfiltfilt
from scipy.spatial.transform import Rotation as R

if __package__:
    from .gait_reference import BASIS, checked
else:
    from gait_reference import BASIS, checked

BASE = 'https://raw.githubusercontent.com/stanfordnmbl/opencap-processing/main/Moco/'
TRIAL = BASE+'exampleSquat/squats1_videoAndMocap.mot'
MODEL = BASE+'models/LaiArnoldModified2017_contacts.osim'


def source_legs(joints, filtered, pose, trans):
    """OpenSim femur, tibia and talus origins in Y-up axes relative to initial pelvis."""
    origins = np.empty((len(pose), 3, 2, 3))
    pelvis = R.from_rotvec(pose[:, 0])
    for k, side in enumerate(('_l', '_r')):
        def offset(name, index=0):
            frame = joints[name+side].findall('frames/*')[index]
            return BASIS @ np.fromstring(frame.findtext('translation'), sep=' ')

        hip = trans + pelvis.apply(offset('hip'))
        femur = pelvis * R.from_rotvec(pose[:, 1+k])
        tibia = femur * R.from_rotvec(pose[:, 4+k])
        knee = joints['walker_knee'+side]
        orientation = knee.findtext('frames/*/orientation')
        axis_frame = R.from_euler('XYZ', np.fromstring(orientation, sep=' '))
        shift = np.zeros_like(trans)
        for axis in knee.findall('SpatialTransform/*')[3:]:
            angle = np.radians(filtered[axis.findtext('coordinates').strip()])
            coefficients = np.fromstring(axis.findtext('.//coefficients'), sep=' ')
            value = float(axis.findtext('.//scale')) * np.polyval(coefficients, angle)
            shift += value[:, None]*np.fromstring(axis.findtext('axis'), sep=' ')
        centre = hip + femur.apply(offset('walker_knee') + axis_frame.apply(shift) @ BASIS.T)
        shin = centre - tibia.apply(offset('walker_knee', 1))
        ankle = shin + tibia.apply(offset('ankle'))
        origins[:, :, k] = np.stack((hip, shin, ankle), axis=1)
    return origins


def transfer_root(pose, legs, bind_joints):
    """Preserve bilateral ankle midpoint displacement across different leg lengths."""
    if __package__:
        from .full_body import skeleton
    else:
        from full_body import skeleton
    _, points = skeleton(bind_joints, pose, np.zeros((len(pose), 3)))
    root = legs[:, 2].mean(axis=1) - points[:, 7:9].mean(axis=1)
    return root - root[0]


def convert(data, model, *, include_legs=False):
    """Read the pinned model's joint axes, including knee coupling polynomials."""
    n = len(data)
    fps = 1/np.mean(np.diff(data['time']))
    if not np.allclose(np.diff(data['time']), 1/fps):
        raise ValueError('nonuniform sampling')
    joints = {e.get('name'):e for e in ElementTree.fromstring(model).findall('./Model/JointSet/objects/*')}
    basis = R.from_matrix(BASIS)
    # Follow the example's 6 Hz cutoff before differentiating any trajectory.
    sos = butter(4, 6, fs=fps, output='sos')
    filtered = {key:sosfiltfilt(sos, data[key]) for key in data.dtype.names if key != 'time'}

    def rotation(name):
        node = joints[name]
        a,b = [R.from_euler('XYZ',np.fromstring(e.text,sep=' ')) for e in node.findall('frames/*/orientation')]
        if node.tag == 'PinJoint':
            q = np.radians(filtered[node.find('coordinates/*').get('name')])
            local = R.from_euler('z',q[:,None])
        elif node.tag == 'CustomJoint':
            local = R.identity(n)
            for axis in node.findall('SpatialTransform/*')[:3]:
                key = axis.findtext('coordinates').strip()
                coefficients = np.fromstring(axis.findtext('.//coefficients'),sep=' ')
                q = np.polyval(coefficients, np.radians(filtered[key]))
                local = local*R.from_rotvec(q[:,None]*np.fromstring(axis.findtext('axis'),sep=' '))
        else:
            raise ValueError(node.tag)
        return basis*a*local*b.inv()*basis.inv()

    pose = np.zeros((n,22,3))
    pose[:,0] = rotation('ground_pelvis').as_rotvec()
    pose[:,[3,6,9]] = rotation('back').as_rotvec()[:,None]/3
    for k,side in enumerate(('_l','_r')):
        pose[:,1+k] = rotation('hip'+side).as_rotvec()
        pose[:,4+k] = rotation('walker_knee'+side).as_rotvec()
        pose[:,7+k] = (rotation('ankle'+side)*rotation('subtalar'+side)).as_rotvec()
        pose[:,10+k] = rotation('mtp'+side).as_rotvec()
        # OpenSim arms point down at zero. Source shoulder includes the
        # entire girdle so factor out a derived clavicle, preserving the arm.
        sign = 1-2*k
        arm = rotation('acromial'+side)
        elevation = np.arccos(np.clip(-arm.apply([0,-1,0])[:,1],-1,1))
        pose[:,13+k,2] = sign*(.15*elevation-.45)
        collar = R.from_rotvec(pose[:,13+k])
        rest = R.from_euler('z',-sign*np.pi/2)
        pose[:,16+k] = (collar.inv()*arm*rest).as_rotvec()
        pose[:,18+k] = (rest.inv()*rotation('elbow'+side)*rotation('radioulnar'+side)*rest).as_rotvec()
    trans = np.column_stack([filtered['pelvis_t'+a] for a in 'xyz'])@BASIS.T
    trans -= trans[0]
    if include_legs:
        return pose, fps, trans, source_legs(joints, filtered, pose, trans)
    return pose, fps, trans


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache',type=Path,default=Path('/tmp'))
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--rig', type=Path, help='avatelier_motion executable for ankle-relative root transfer')
    args = parser.parse_args()
    args.cache.mkdir(parents=True,exist_ok=True)
    mot = checked(args.cache/'squat.mot',TRIAL,'2ac8d4f9e0ea31cef3ff4075e9b4433501055099171feda907fa9f1b21c09257')
    model = checked(args.cache/'squat.osim',MODEL,'a83169c1ca7e38ebb6a1689d17ae58fe98c72f091fedd4b6ac7cbcc1c644c163')
    data = np.genfromtxt(mot.decode().split('endheader')[1].strip().splitlines(),names=True)
    pose, fps, original, legs = convert(data, model, include_legs=True)
    trans = original
    if args.rig:
        import subprocess
        if __package__:
            from .full_body import bind
        else:
            from full_body import bind
        joints, _, _ = bind(subprocess.check_output([args.rig, '--bind-bones'], text=True))
        trans = transfer_root(pose, legs, joints)
    np.savez(args.output,poses=pose.reshape(len(pose),-1),mocap_framerate=fps,
             trans=trans,source_trans=original,source_legs_m=legs,source_ik=data,source_url=TRIAL,up='y')


if __name__ == '__main__':
    main()
