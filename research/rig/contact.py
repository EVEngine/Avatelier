"""Offline shoulder contact on the default display rig. FCL coordinates are mm."""
import fcl
import numpy as np
from scipy.spatial.transform import Rotation

from scipy.ndimage import gaussian_filter1d

from kinematics import HANDS


def model(vertices, triangles):
    tree = fcl.BVHModel()
    tree.beginModel(len(triangles), len(vertices))
    tree.addSubModel(np.ascontiguousarray(vertices, dtype=float),
                     np.ascontiguousarray(triangles, dtype=np.int32))
    tree.endModel()
    return fcl.CollisionObject(tree)


def distance(a, b):
    result = fcl.DistanceResult()
    gap = fcl.distance(a, b, fcl.DistanceRequest(enable_nearest_points=True), result)
    if not np.isfinite(gap):
        raise ValueError('invalid triangle distance')
    return gap, np.asarray(result.nearest_points)


def intersects(a, b):
    return bool(fcl.collide(a, b, fcl.CollisionRequest(), fcl.CollisionResult()))


def register(joints, parts):
    """Rigid template adjustments about the elbow and sternoclavicular landmarks."""
    result = []
    for name, owner, vertices, faces, color in parts:
        bone, side = name[:-2], name[-2:]
        if bone in ('humerus', 'clavicle'):
            anchor, angle = ('elbow', -1.5) if bone == 'humerus' else ('clavicle', 4.2)
            p = joints[anchor+side]
            turn = Rotation.from_euler('z', angle if side == '.L' else -angle, degrees=True)
            vertices = p + turn.apply(vertices-p)
        result.append((name, owner, vertices, faces, color))
    return result


class Shoulder:
    def __init__(self, joints, parts, side):
        self.side = side
        self.sign = 1 if side == '.L' else -1
        self.origin = joints['shoulder'+side]*1000
        meshes = {name: (v, t) for name, _, v, t, _ in parts}
        def local(name):
            v, t = meshes[name+side]
            return 1000*v-self.origin, t
        self.arm = model(*local('humerus'))
        self.collar = model(*local('clavicle'))
        v, t = local('scapula')
        self.blade = model(v, t)
        # Geometric proxy on this display template, not a labelled cartilage mesh.
        x, y, z = v[t].mean(1).T
        patch = (self.sign*x > -40) & (y < 10) & (y > -35) & (abs(z) < 28)
        self.socket = model(v, t[patch])

    def place(self, frames, i):
        inv = np.linalg.inv(frames['scapula'+self.side][i])
        def local(name):
            m = inv @ frames[name+self.side][i]
            r = m[:3,:3]
            return r, r@self.origin+1000*m[:3,3]-self.origin
        self.collar.setTransform(fcl.Transform(*local('clavicle')))
        self.rotation, self.offset = local('shoulder')
        self.move(np.zeros(3))

    def move(self, shift):
        self.arm.setTransform(fcl.Transform(self.rotation, self.offset+shift))

    def gaps(self):
        return [distance(self.arm, obj) for obj in (self.socket, self.blade, self.collar)]

    def solve(self, seed):
        # Sequential projection onto local tangent planes. Start outside the
        # socket and retreat to the last clear iterate if a feature switches.
        prev = None
        best = None
        score = np.inf
        shift = seed
        for step in range(38):
            self.move(shift)
            gaps = self.gaps()
            d = np.array([g for g, _ in gaps])
            if d.min() < .01:
                if prev is None:
                    shift = np.array([self.sign*(18.+step), -4., 2.])
                else:
                    shift = (prev+shift)/2
                continue
            if d.min() >= .7 and 1.35 <= d[0] <= 2.05:
                cost = abs(d[0]-1.7)+.01*np.linalg.norm(shift)
                if cost < score:
                    best, score = shift.copy(), cost
            prev = shift
            normals = np.array([(pair[0]-pair[1])/gap for gap,pair in gaps])
            bounds = normals@shift + [1.7,.95,.95]-d
            trial = .75*shift
            for _ in range(12):
                for k,n in enumerate(normals):
                    delta = bounds[k]-trial@n
                    trial += (delta if k == 0 else max(0.,delta))*n
            if best is not None and np.linalg.norm(trial-shift) < .04:
                break
            shift = trial
        if best is None or np.linalg.norm(best) > 20:
            raise ValueError(f'no bounded shoulder contact for {self.side}: {d}')
        self.move(best)
        return best


def resolve(joints, parts, frames):
    """Return new display meshes and frames. Preserve elbow, wrist and finger chains."""
    parts = register(joints, parts)
    out = dict(frames)
    for side in ('.L', '.R'):
        solver = Shoulder(joints, parts, side)
        blade = frames['scapula'+side]
        local = np.zeros((len(blade),3))
        seed = np.array([16.*solver.sign,-4.,2.])
        for i in range(len(blade)):
            solver.place(frames, i)
            seed = local[i] = solver.solve(seed)
        # Smooth only in scapula coordinates. Recheck all surfaces after
        # filtering, reducing the blend where a new closest feature appears.
        smooth = gaussian_filter1d(local, 2, axis=0, mode='nearest')
        for i, shift in enumerate(local):
            solver.place(frames, i)
            for blend in (1., .75, .5, .25, 0.):
                candidate = shift + blend*(smooth[i]-shift)
                solver.move(candidate)
                socket, blade_gap, collar_gap = (g for g, _ in solver.gaps())
                if 1.25 <= socket <= 2.15 and min(blade_gap, collar_gap) >= .65:
                    local[i] = candidate
                    break
            else:
                raise ValueError(f'contact check failed at {side} sample {i}')
            if distance(solver.blade, solver.collar)[0] < .5:
                raise ValueError(f'clavicle registration invalid at {side} sample {i}')
        move = np.einsum('nij,nj->ni',blade[:,:3,:3],local)/1000
        keys = [k+side for k in ('shoulder','elbow','ulna','radius','wrist','hand')]
        for key in keys+[k for k in HANDS if k.endswith(side)]:
            out[key] = frames[key].copy()
            out[key][:,:3,3] += move
    return parts, out
