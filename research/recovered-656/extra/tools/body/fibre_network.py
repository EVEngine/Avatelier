"""Reduced muscle lines, tendon transmission and intermuscular shear in SI units."""
import subprocess
import numpy as np
from scipy.spatial.distance import cdist
from scipy.signal import lfilter

if __package__:
    from .core_dynamics import BODY, PARENT, apply, skeleton
else:
    from core_dynamics import BODY, PARENT, apply, skeleton


def owner(frame):
    """Nearest core node. Vertebral and digital frames retain their actual transforms."""
    if frame in BODY:
        return BODY.index(frame)
    if frame[0] in 'CTL' and frame[1:].isdigit():
        return {'L':3, 'C':12, 'T':6 if int(frame[1:]) >= 7 else 9}[frame[0]]
    side = int(frame.endswith('.R'))
    name = frame[:-2]
    if name.startswith('toe'):
        return 10+side
    return {'scapula':13, 'ulna':18, 'radius':18, 'patella':4,
            'biceps_join':16}.get(name, 20)+side


def ancestors(node):
    path = set()
    while node > 0:
        path.add(node)
        node = PARENT[node]
    return path


def lag(x, fps, seconds):
    alpha = -np.expm1(-1/(fps*seconds))
    return lfilter([alpha], [1., alpha-1], x-x[0], axis=0)+x[0]


class Network:
    def __init__(self, exe):
        rows = subprocess.check_output([exe, '--bind-fibres'], text=True).splitlines()
        table = {}
        for row in rows:
            name, kind, a, b, *data = row.split()
            xyz = np.array(data, float)
            table[name] = kind, a, b, xyz[:3], xyz[3:6], xyz[6]
        self.names, self.lines, centres, lengths, volumes = [], [], [], [], []
        # Continue each muscle through its named series tendon where available.
        tendons = {'biceps_long':'elbow_tendon', 'biceps_short':'elbow_tendon',
                   'quadriceps':'quadriceps_tendon', 'soleus':'achilles',
                   'gastrocnemius':'achilles', 'gastrocnemius_lateral':'achilles'}
        for name, (kind, a, b, x, y, volume) in table.items():
            if kind != 'muscle':
                continue
            i = len(self.names)
            self.names.append(name)
            centres.append((x+y)/2)
            volumes.append(volume)
            lengths.append(np.linalg.norm(y-x))
            lines = [(a,b,x,y)]
            base, tag = name[:-2], name[-2:]
            if base in tendons:
                _, u, v, p, q, _ = table[tendons[base]+tag]
                lines.append((u,v,p,q))
            for u,v,p,q in lines:
                left, right = ancestors(owner(u)), ancestors(owner(v))
                # Each span exerts equal and opposite forces. Common ancestors
                # see zero net torque. One activation drives every crossed joint.
                self.lines.append((i,u,v,p,q,left-right,right-left))
        self.length = np.maximum(.005, lengths)
        self.peak = np.clip(250000*np.array(volumes)/self.length, 1., 1800.)
        centres = np.array(centres)
        distance = cdist(centres, centres)
        # Local links in bind space. Do not join opposite sides across the chest.
        adjacent = (distance < .075) & (np.outer(centres[:,0],centres[:,0]) > 0)
        weight = adjacent*np.exp(-(distance/.04)**2)
        np.fill_diagonal(weight, 0.)
        self.links = weight / max(1., weight.sum(axis=1).max())

    def paths(self, joints, pose, trans, blades):
        frames, xyz = skeleton(joints, pose, trans, blades)
        # Dense in time, sparse in joint/line pairs.
        arms, indices, fibres = [], [], []
        extension = np.zeros((len(pose), len(self.names)))
        for i,a,b,x,y,left,right in self.lines:
            start, end = apply(frames[a], x), apply(frames[b], y)
            length = np.linalg.norm(end-start, axis=1)
            extension[:,i] += length-np.linalg.norm(y-x)
            direction = (end-start)/np.maximum(length[:,None], 1e-6)
            for region, point, pull in ((left,start,direction), (right,end,-direction)):
                for j in sorted(region):
                    indices.append(j)
                    fibres.append(i)
                    arms.append(np.cross(point-xyz[:,j], pull))
        return extension/self.length, np.array(indices), np.array(fibres), np.stack(arms, axis=1)

    def solve(self, joints, pose, fps, trans, blades, demand, fascia=1.):
        strain, joint, muscle, arm = self.paths(joints, pose, trans, blades)
        # Sliding rest state follows slowly. The symmetric graph Laplacian
        # transfers shear between adjacent compartments before tensile clamping.
        transient = strain-lag(strain, fps, .15)
        diff = transient*self.links.sum(axis=1)-transient@self.links
        shear = fascia*.25*diff
        passive = np.clip(.4*np.maximum(0., strain-.06)+shear, 0., .25)*self.peak
        gain = self.peak*np.exp(-np.square(strain/.55))
        # Solve nonnegative bounded recruitment by projected gradient on
        # squared residual torque plus effort. Batch operations use sparse pairs.
        J = np.eye(22)[joint]
        M = np.eye(len(self.names))[muscle]
        def project(force):
            return J.T @ (arm*force[:,muscle,None])
        def transpose(tau):
            return np.sum(arm*tau[:,joint], axis=2)@M
        target = demand-project(passive)
        # Bound spectral radius with row/column sums of absolute moment arms.
        mat = np.abs(arm)*gain[:,muscle,None]
        bound = (J.T@mat).max(axis=(1,2)) * (mat.sum(axis=2)@M).max(axis=1)
        activation = np.zeros_like(gain)
        trial = activation.copy()
        for step in range(30):
            gradient = transpose(project(gain*trial)-target)*gain+4*trial
            updated = np.clip(trial-gradient/(bound[:,None]+4), 0., 1.)
            trial = updated+(updated-activation)*(step/(step+3))
            activation = updated
        activation = lag(activation, fps, .035)
        tension = passive+gain*activation
        torque = project(tension)
        return torque, dict(activation=activation, tension_N=tension, strain=strain,
                            shear_N=shear*self.peak, names=np.array(self.names))
