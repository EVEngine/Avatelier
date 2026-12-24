"""Force plate replay, with the vertical datum registered to the display feet."""
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import ConvexHull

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

    def register(self, pose, trans, blades, fps):
        frames, _ = skeleton(self.joints, pose, trans, blades)
        def height(key):
            m = frames[key]
            return np.min(m[:,1,:3]@self.hulls[key].T, axis=1)+m[:,1,3]
        foot = np.stack([np.minimum(height('ankle'+s),height('toe'+s)) for s in ('.L','.R')],axis=1)
        vertical = np.maximum(self.force[:,:,1]-20.,0.)
        # Preserve relative motion of the legs. Translate only the root in
        # height, leaving belt travel and swing timing as recorded.
        offset = -(vertical*foot).sum(axis=1)/vertical.sum(axis=1).clip(min=1.)
        offset = gaussian_filter1d(offset, max(.5, fps*.025))
        offset = np.maximum(offset, -foot.min(axis=1))
        corrected = trans.copy()
        corrected[:,1] += offset
        self.height = foot+offset[:,None]
        return corrected

    def reactions(self, force, moment, points, diag):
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
