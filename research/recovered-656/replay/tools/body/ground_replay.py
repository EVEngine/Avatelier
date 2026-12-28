"""Force plate replay, with the vertical datum registered to the display feet."""
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation as R

if __package__:
    from .full_body import skeleton
else:
    from full_body import skeleton


class Ground:
    def __init__(self, source, rig, n):
        with np.load(source, allow_pickle=False) as d:
            self.mass = float(d['subject_kg'])
            self.force, self.cop, self.free = (d[key].copy() for key in ('grf_N','cop_m','free_Nm'))
        if any(x.shape != (n,2,3) or not np.isfinite(x).all() for x in (self.force,self.cop,self.free)):
            raise ValueError('expected registered left/right force plates for every sample')
        self.joints = rig[0]
        self.cop += self.joints['pelvis']
        self.source_floor = self.cop[:,:,1].copy()
        self.cop[:,:,1] = 0.
        self.hulls = {}
        for side in ('.L','.R'):
            for segment in ('toe','ankle'):
                v = np.vstack([v for _,o,v,_,_ in rig[1] if o.startswith(segment) and o.endswith(side)])
                self.hulls[segment+side] = v[ConvexHull(v).vertices]

    def contacts(self, frames):
        # The lowest vertex and its fore-aft lever on each foot.
        def low(key):
            m = frames[key]
            hull = self.hulls[key]
            idx = (m[:,1,:3]@hull.T).argmin(axis=1)
            return np.einsum('nij,nj->ni',m[:,:3,:3],hull[idx])+m[:,:3,3]
        points = []
        for side in ('.L','.R'):
            toe, heel = low('toe'+side), low('ankle'+side)
            points.append(np.where((toe[:,1]<heel[:,1])[:,None],toe,heel))
        return np.stack(points,axis=1)

    def register(self, pose, trans, blades, fps):
        # Damped least-squares stance IK. Correct unequal heel and toe
        # heights while penalising fore-aft ankle travel on both legs.
        from scipy.ndimage import maximum_filter1d
        frames, xyz = skeleton(self.joints, pose, trans, blades)
        load = np.maximum(self.force[:,:,1], 0.)
        shared = np.clip((load.min(axis=1)-10.)/40.,0.,1.)
        shared = maximum_filter1d(shared, size=2*round(.04*fps)+1)
        adjusted = pose.copy()
        n = len(pose)
        angles = np.zeros((n, 8))
        # With inferred support, matching heights alone can raise the
        # planted foot and force a compensating drop of the whole pelvis.
        # Keep the mean height near the original lower sole as well.
        if preserve_floor:
            floor = self.contacts(frames)[:, :, 1].min(axis=1)
            damping = np.diag([.0001, 1., 1., .02])
        else:
            damping = np.diag([.0001, .42, .42])
        # Pelvis pitch and roll, then bilateral hip, knee and ankle pitch.
        for iteration in range(4):
            points = self.contacts(frames)
            jac = np.zeros((n, len(damping), 8))
            for k, sign in enumerate((1.,-1.)):
                foot = points[:, k]
                ankle = xyz[:, 7+k]
                jac[:,0,0] -= sign*(foot[:,2]-xyz[:,0,2])
                jac[:,0,1] += sign*(xyz[:,1+k,0]-xyz[:,0,0])
                if preserve_floor:
                    jac[:,3,0] -= .5*(foot[:,2]-xyz[:,0,2])
                    jac[:,3,1] += .5*(xyz[:,1+k,0]-xyz[:,0,0])
                jac[:,1+k,0] = ankle[:,1]-xyz[:,0,1]
                for idx, slot in ((1+k,2+k),(4+k,4+k),(7+k,6+k)):
                    jac[:,0,slot] = -sign*(foot[:,2]-xyz[:,idx,2])
                    if preserve_floor:
                        jac[:,3,slot] = .5*sign*jac[:,0,slot]
                    jac[:,1+k,slot] = ankle[:,1]-xyz[:,idx,1]
            goal = np.einsum('nij,nj->ni', jac, angles)
            goal[:,0] -= points[:,0,1]-points[:,1,1]
            goal[:,1:3] = 0.
            if preserve_floor:
                goal[:,3] -= points[:,:,1].mean(axis=1) - floor
            inv = jac.transpose(0,2,1)
            system = jac@inv+np.diag([.0001,.025,.025])
            update = (inv@np.linalg.solve(system,goal[:,:,None]))[:,:,0]
            angles = gaussian_filter1d(np.clip(update, -.10, .10)*shared[:,None],
                                       max(.5,.025*fps),axis=0)
            if correct_roll and iteration == 3:
                # Reduce the remaining contact height difference without
                # another sagittal correction to the ankle trajectory.
                gap = points[:, 0, 1] - points[:, 1, 1]
                lever = jac[:, 0, 1]
                step = -gap*lever/(lever**2 + .1**2)
                angles[:, 1] += .5*gaussian_filter1d(step*shared, .025*fps)
            tilt = R.from_euler('x', angles[:,0:1])
            roll = R.from_euler('z', angles[:,1:2])
            pelvis = R.from_rotvec(pose[:,0])
            upper = roll*tilt*pelvis
            adjusted[:,0] = upper.as_rotvec()
            adjusted[:,3] = (upper.inv()*pelvis*R.from_rotvec(pose[:,3])).as_rotvec()
            for k in range(2):
                parent = upper
                original = pelvis
                total = angles[:,0].copy()
                for idx,slot in ((1+k,2+k),(4+k,4+k),(7+k,6+k)):
                    original = original*R.from_rotvec(pose[:,idx])
                    total += angles[:,slot]
                    world = R.from_euler('x',total[:,None])*original
                    adjusted[:,idx] = (parent.inv()*world).as_rotvec()
                    parent = world
            frames, xyz = skeleton(self.joints, adjusted, trans, blades)
        self.pitch = np.rad2deg(angles[:,0])
        points = self.contacts(frames)
        foot = points[:,:,1]
        vertical = np.maximum(load-20.,0.)
        offset = -(vertical*foot).sum(axis=1)/vertical.sum(axis=1).clip(min=1.)
        offset = gaussian_filter1d(offset, max(.5, fps*.025))
        offset = np.maximum(offset, -foot.min(axis=1))
        corrected = trans.copy()
        corrected[:,1] += offset
        self.height = foot+offset[:,None]
        return adjusted, corrected

    def reactions(self, force, moment, points, diag):
        diag['contact_pitch_deg'] = self.pitch
        for k, side in enumerate(('L','R')):
            reaction = self.force[:,k]
            cop = self.cop[:,k]
            free = self.free[:,k]
            diag['ankle.'+side+'_ground_N'] = reaction[:,1]
            diag['foot_'+side+'_clearance_mm'] = 1000*self.height[:,k]
            diag['foot_'+side+'_raw_cop_y_m'] = self.source_floor[:,k]
            # Retain the measured resultant and free moment on the foot.
            # Transfer a fraction to the forefoot as pressure advances.
            distal = np.clip((cop[:,2]-points[:,7+k,2]-.10)/.07, 0., 1.)
            for i, frac in ((7+k, 1-distal), (10+k, distal)):
                force[:,i] -= reaction*frac[:,None]
                moment[:,i] -= (np.cross(cop-points[:,i], reaction)+free)*frac[:,None]
