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


def convert(data, model):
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
    return pose, fps, trans-trans[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache',type=Path,default=Path('/tmp'))
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    args.cache.mkdir(parents=True,exist_ok=True)
    mot = checked(args.cache/'squat.mot',TRIAL,'2ac8d4f9e0ea31cef3ff4075e9b4433501055099171feda907fa9f1b21c09257')
    model = checked(args.cache/'squat.osim',MODEL,'a83169c1ca7e38ebb6a1689d17ae58fe98c72f091fedd4b6ac7cbcc1c644c163')
    data = np.genfromtxt(mot.decode().split('endheader')[1].strip().splitlines(),names=True)
    pose,fps,trans = convert(data,model)
    np.savez(args.output,poses=pose.reshape(len(pose),-1),mocap_framerate=fps,
             trans=trans,source_ik=data,source_url=TRIAL,up='y')


if __name__ == '__main__':
    main()
