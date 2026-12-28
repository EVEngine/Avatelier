"""Reduced muscle lines, tendon transmission and intermuscular shear in SI units."""
import subprocess
import numpy as np
from scipy.spatial.distance import cdist
from scipy.signal import lfilter

if __package__:
    from .core_dynamics import BODY, PARENT, apply, skeleton
else:
    from core_dynamics import BODY, PARENT, apply, skeleton


# OpenSim Gait2392 max_isometric_force (N), rounded per compartment.
# A shared activation represents parallel heads in the reduced hip model.
# quadriceps is the biarticular rectus line, hamstrings the biceps long
# head. Vasti and the two semis have their own lines. Leave iliopsoas
# on the geometric estimate until its pelvic wrapping is represented.
HIP_ACTIVE_N = {
    'gluteus': 573 + 819 + 552, 'gluteus_medius': 819 + 573 + 653,
    'gluteus_minimus': 270 + 285 + 323, 'piriformis': 444,
    'quadratus_femoris': 381, 'tensor_fasciae_latae': 233, 'sartorius': 156,
    'quadriceps': 1169, 'hamstrings': 896, 'semitendinosus': 410,
    'semimembranosus': 1288, 'adductors': 381 + 343 + 488,
    'adductor_longus': 627, 'adductor_brevis': 429, 'gracilis': 162,
}


SPINE_SHARES = (.5, 1/3, 1/6)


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


def hip_slide(brim, front, back, centre, up):
    """Slide the anterior guide towards the return point in deep flexion.

    Height is measured in the femur frame. Return both the fraction and
    its derivative with respect to the brim in that frame (world basis).
    """
    height = np.sum((brim-centre)*up, axis=1)
    u = np.clip((-height-.034)/.026, 0., 1.)
    fraction = u*u*(3-2*u)
    gradient = (-6*u*(1-u)/.026)[:, None]*up
    return front + fraction[:, None]*(back-front), fraction, gradient


class Network:
    def __init__(self, exe):
        rows = subprocess.check_output([exe, '--bind-paths'], text=True).splitlines()
        table = {}
        self.pulleys = {}
        for row in rows:
            name, kind, a, b, *data = row.split()
            xyz = np.array(data, float)
            if len(xyz) == 10:
                self.pulleys[name] = xyz[7:]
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
            guides = {'forearm_flexor':'flexor_index','forearm_extensor':'extensor_index',
                      'flexor_hallucis_longus':'toe_flexor1','flexor_digitorum_longus':'toe_flexor2',
                      'extensor_digitorum_longus':'toe_extensor2'}
            if base in guides:
                _, u, v, p, q, _ = table[guides[base]+tag]
                lines.extend([(b,u,y,p), (u,v,p,q)])
            for u,v,p,q in lines:
                left, right = ancestors(owner(u)), ancestors(owner(v))
                # Each span exerts equal and opposite forces. Common ancestors
                # see zero net torque. One activation drives every crossed joint.
                self.lines.append((i,u,v,p,q,left-right,right-left))
        self.length = np.maximum(.005, lengths)
        self.peak = np.clip(250000*np.array(volumes)/self.length, 1., 1800.)
        # Keep passive elasticity and intermuscular shear independent of
        # active strength. The mesh length includes series connective tissue.
        self.active_peak = np.array([HIP_ACTIVE_N.get(name[:-2], peak)
                                     for name, peak in zip(self.names, self.peak)])
        # Gait2392 ercspn_l/r is one actuator per side. Partition its
        # maximum isometric force by the bind cross-section estimates.
        for side in ('.L', '.R'):
            group = [self.names.index(base+side) for base in ('longissimus', 'iliocostalis', 'spinalis')]
            self.active_peak[group] = 2500.*self.peak[group]/self.peak[group].sum()
        self.extensors = np.array([i for i, name in enumerate(self.names)
                                   if name.startswith(('longissimus.', 'iliocostalis.'))])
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
            if self.names[i].startswith(('longissimus.', 'iliocostalis.')):
                # Parallel fascicles terminate at different levels along
                # the displayed envelope. Integrate over equal thirds of
                # its length with one shared activation and total force.
                for node, fraction in ((3, 1/3), (6, 2/3), (9, 1.)):
                    tip = apply(frames[BODY[node]], x + fraction*(y-x))
                    chord = tip-start
                    length = np.linalg.norm(chord, axis=1)
                    extension[:, i] += (length-fraction*self.length[i])/3
                    pull = -chord/(3*np.maximum(length[:, None], 1e-6))
                    for level in range(3, node+1, 3):
                        indices.append(level)
                        fibres.append(i)
                        arms.append(np.cross(tip-xyz[:, level], pull))
                continue
            if a.startswith('knee.') and b.startswith('ankle.'):
                # Virtual work includes the moving talar pivot. Sample in
                # shin axes, then rotate the gradient to world axes.
                node = owner(b)
                h = 1e-5
                samples = spatial_samples(pose[:, node], h)
                travel = talar_travel(samples[:, 0], joints['crown'][1]/1.75)
                axis = joints[b]-travel[:, None]*np.array([0., 0., 1.])
                tip = axis+R.from_rotvec(samples).apply(y-axis)
                spans = np.linalg.norm(tip-x, axis=1).reshape(6, -1)
                grad = (spans[:3]-spans[3:]).T/(2*h)
                extension[:, i] += np.linalg.norm(end-start, axis=1)-np.linalg.norm(y-x)
                indices.append(node)
                fibres.append(i)
                arms.append(-np.einsum('nij,nj->ni', frames[a][:, :3, :3], grad))
                continue
            length = np.linalg.norm(end-start, axis=1)
            direction = (end-start)/np.maximum(length[:,None], 1e-6)
            if a == 'pelvis' and self.names[i].startswith(('iliacus.', 'psoas_major.')):
                centre = xyz[:, BODY.index(b)]
                back = apply(frames[b], joints[b] + [y[0]-joints[b][0], -.051, -.024])
                guide, fraction, grad = hip_slide(start, end, back, centre, frames[b][:,:3,1])
                delta = back-end
                span = np.linalg.norm(delta, axis=1)
                gap = np.linalg.norm(guide-start, axis=1)
                tangent = (guide-start)/np.maximum(gap[:,None], 1e-9)
                # The following rigid span already contributes zero strain.
                # Subtract its released length here. Differentiate the two
                # spans together to include work of the sliding contact.
                length = gap - fraction*span
                direction = tangent + (span-(delta*tangent).sum(1))[:,None]*grad
                # Equivalent resultant about the femur at the pelvic point.
                end = start
            pulley = self.pulleys.get(self.names[i])
            if pulley is not None:
                # The guide and origin are rigidly attached to the same
                # scapula. Differentiate the blended path w.r.t. insertion,
                # including the change in engagement, for virtual work.
                eye = apply(frames[a], pulley)
                up = frames[a][:,:3,1]
                height = np.sum((end-apply(frames[a], y))*up, axis=1)
                u = np.clip(height/.060, 0., 1.)
                weight = u*u*(3-2*u)
                distal = np.linalg.norm(end-eye, axis=1)
                extra = np.linalg.norm(pulley-x)+distal-length
                tangent = (end-eye)/np.maximum(distal[:,None], 1e-6)
                direction += weight[:,None]*(tangent-direction)
                direction += (extra*6*u*(1-u)/.060)[:,None]*up
                length += weight*extra
                # The distributed guide reaction is equivalent to the
                # opposite resultant at the insertion for a rigid blade.
                start = end
            extension[:,i] += length-np.linalg.norm(y-x)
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
        # Partial relaxation leaves an elastic component during held poses.
        transient = strain-.8*lag(strain, fps, .15)
        diff = transient*self.links.sum(axis=1)-transient@self.links
        shear = fascia*.25*diff
        passive = np.clip(.4*np.maximum(0., strain-.06)+shear, 0., .25)*self.peak
        gain = self.active_peak*np.exp(-np.square(strain/.55))
        # Solve nonnegative bounded recruitment by projected gradient on
        # squared residual torque plus effort. Batch operations use sparse pairs.
        # Each branch starts at the lumbar level and continues through
        # its insertion level. Arms already include the force fractions.
        # Reuse the parent column for the first branch.
        muscle = muscle.copy()
        parent = np.r_[np.arange(len(self.names)), np.repeat(self.extensors, 2)]
        branch = np.column_stack((self.extensors,
                                  np.arange(len(self.names), len(parent)).reshape(-1, 2)))
        for i, columns in zip(self.extensors, branch):
            selection = muscle == i
            muscle[selection] = columns[np.cumsum(joint[selection] == 3)-1]
        effort = np.full(len(parent), 4.)
        effort[branch] = 4.*np.array(SPINE_SHARES)
        J = np.eye(22)[joint]
        M = np.eye(len(parent))[muscle]
        def project(force):
            return J.T @ (arm*force[:,muscle,None])
        def transpose(tau):
            return np.sum(arm*tau[:,joint], axis=2)@M
        # Weight small joints so a large lumbar load cannot borrow an
        # implausibly large compensating torque at the neck or wrist.
        weight = np.ones(22)
        weight[[12,15,20,21]] = 3.
        weight[[9,18,19]] = 1.6
        target = demand-project(passive[:, parent])
        strength = gain[:, parent]
        # Diagonal majorizer of the weighted Gram matrix. Small moment
        # arms (e.g. forearm muscles) must not inherit thigh-sized step bounds.
        mat = np.abs(arm)*strength[:,muscle,None]*weight[joint,None]
        bound = np.sum(mat*(J.T@mat)[:,joint], axis=2)@M
        activation = np.zeros_like(strength)
        trial = activation.copy()
        for step in range(30):
            gradient = transpose((project(strength*trial)-target)*weight[:,None]**2)*strength+effort*trial
            updated = np.clip(trial-gradient/(bound+effort), 0., 1.)
            trial = updated+(updated-activation)*(step/(step+3))
            activation = updated
        activation = lag(activation, fps, .035)
        torque = project(passive[:, parent]+strength*activation)
        # Single-belly renderers consume the capacity-weighted average.
        regional = activation[:, branch]
        activation = activation[:, :len(self.names)].copy()
        activation[:, self.extensors] = regional @ SPINE_SHARES
        tension = passive+gain*activation
        return torque, dict(spine_activation=regional, spine_indices=self.extensors.copy(),
                            activation=activation, tension_N=tension, strain=strain,
                            shear_N=shear*self.peak, names=np.array(self.names))
