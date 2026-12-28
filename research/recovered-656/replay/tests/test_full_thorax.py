"""Thoracic and axillary tissue contact and loft continuity."""
import os
from pathlib import Path
import subprocess
import unittest

import numpy as np
from scipy.spatial import cKDTree

from tools.body.full_body import bind, load_clip, skeleton
from tools.body.tissue_view import bind_volumes, snapshot, _volume6


def sampled_overlap(surface, solid):
    """Estimate depth (mm) and area (mm²) from triangle centres inside a closed mesh.

    Counts full face area at each inside sample. A narrow intersection may
    miss all samples, so keep a separate triangle intersection check.
    """
    centres = surface.mean(axis=1)
    near = np.all((centres >= solid.min(axis=(0, 1))) &
                  (centres <= solid.max(axis=(0, 1))), axis=1)
    # Odd-even ray count along +Z. Discard faces parallel to the ray.
    a, b, c = solid.transpose(1, 0, 2)
    u, v = b-a, c-a
    normal = np.cross(u, v)
    valid = abs(normal[:, 2]) > 1e-13
    det = np.where(valid, normal[:, 2], 1.)
    p = centres[near, None]-a
    s = (p[:,:,0]*v[:,1]-p[:,:,1]*v[:,0])/det
    r = (u[:,0]*p[:,:,1]-u[:,1]*p[:,:,0])/det
    hits = valid & (s >= 0) & (r >= 0) & (r+s <= 1) & (s*u[:,2]+r*v[:,2] > p[:,:,2])
    inside = hits.sum(axis=1) % 2 == 1
    if not inside.any():
        return 0., 0.

    def dot(x, y):
        return (x*y).sum(axis=-1)

    # Find the closest point on each closed triangle, including its edges.
    points = centres[near][inside, None]
    distance2 = np.full((len(points), len(a)), np.inf)
    projects = np.broadcast_to(dot(normal, normal) > 1e-30, distance2.shape).copy()
    for start, end in ((a, b), (b, c), (c, a)):
        edge, delta = end-start, points-start
        t = np.clip(dot(delta, edge)/np.maximum(dot(edge, edge), 1e-24), 0., 1.)
        gap = delta-t[:,:,None]*edge
        distance2 = np.minimum(distance2, dot(gap, gap))
        projects &= dot(delta, np.cross(normal, edge)) >= 0.
    plane2 = dot(points-a, normal)**2/np.maximum(dot(normal, normal), 1e-30)
    depth = np.sqrt(np.where(projects, plane2, distance2).min(axis=1))
    x, y, z = surface[near][inside].transpose(1, 0, 2)
    area = np.linalg.norm(np.cross(y-x, z-x), axis=1).sum()/2
    return 1000*depth.max(), 1e6*area


def edge_hits(faces, edges):
    """Möller-Trumbore for the three directed edges of each candidate pair."""
    a, b, c = faces.transpose(1,0,2)
    u, v = b-a, c-a
    hits = np.zeros(len(a), bool)

    def dot(x, y):
        return (x*y).sum(axis=1)

    for j in range(3):
        origin = edges[:,j]
        direction = edges[:,(j+1)%3]-origin
        h = np.cross(direction, v)
        s = origin-a
        det = dot(u,h)
        valid = abs(det)>1e-14
        det[~valid] = 1
        x = dot(s,h)/det
        z = np.cross(s,u)
        y = dot(direction,z)/det
        t = dot(v,z)/det
        hits |= valid & (x>=0) & (y>=0) & (x+y<=1) & (t>=0) & (t<=1)
    return hits


def crossing_count(fan, ribs):
    low, high = fan.min(1), fan.max(1)
    left, right = ribs.min(1), ribs.max(1)
    mid = (left+right)/2
    radius = np.linalg.norm(left-mid,axis=1).max()
    candidates = cKDTree(mid).query_ball_point((low+high)/2, radius+np.linalg.norm(high-low,axis=1)/2)
    i = np.repeat(np.arange(len(fan)), [len(ids) for ids in candidates])
    if not len(i):
        return 0
    j = np.concatenate(candidates).astype(int)
    keep = ((high[i]>=left[j]) & (right[j]>=low[i])).all(1)
    i, j = i[keep], j[keep]
    hits = edge_hits(fan[i],ribs[j]) | edge_hits(ribs[j],fan[i])
    return len(np.unique(i[hits]))


class Thorax(unittest.TestCase):
    def test_abducted_latissimus_clearance(self):
        exe = Path('build/core/avatelier_motion')
        joints, parts, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        volumes = bind_volumes(exe)
        # Controller samples at shoulder height and overhead.
        pose = np.zeros((2,22,3))
        for k, sign in enumerate((-1,1)):
            pose[:,13+k,2] = sign*np.array([.21136509,.07466567])
            pose[:,16+k,2] = sign*np.array([-.21028823,-.94568969])
        blades = np.repeat([[.35617109],[.6447543]], 2, axis=1)
        frames, _ = skeleton(joints, pose, np.zeros((2,3)), blades)
        for i, angle in enumerate((90,140)):
            meshes = {n: v[t] for n, v, t, _ in snapshot(exe, frames, i, {}, volumes)}
            for side in ('.L','.R'):
                with self.subTest(angle=angle, side=side):
                    fan = np.concatenate([p for n,p in meshes.items()
                                          if n.startswith('latissimus_') and n.endswith(side)])
                    self.assertEqual(self_crossings(fan), 0)
                    self.assertEqual(crossing_count(fan, meshes['triceps_long'+side]), 0)
                    for n, key, v, t, _ in parts:
                        if n in ('scapula'+side, 'humerus'+side):
                            m = frames[key][i]
                            bone = v[t] @ m[:3,:3].T + m[:3,3]
                            self.assertEqual(crossing_count(fan, bone), 0, n)
                            self.assertEqual(crossing_count(meshes['teres_major'+side], bone), 0, n)

    def test_teres_elevation_continuity(self):
        exe = Path('build/core/avatelier_motion')
        joints, _, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        volumes = bind_volumes(exe)
        # Adjacent 60 Hz controller outputs around 125 and 139 degrees.
        # The radial solver used to switch sides of the shaft at these poses.
        for samples in (
            [(.12058005, -.72067660, .50423260),
             (.11929898, -.72800001, .50632176),
             (.11798823, -.73525883, .50842314)],
            [(.07843209, -.92231624, .62253451),
             (.07713357, -.93005852, .63002023),
             (.07588391, -.93786712, .63745009)],
        ):
            collar, arm, blade = np.array(samples).T
            pose = np.zeros((3,22,3))
            for k, sign in enumerate((-1,1)):
                pose[:,13+k,2] = sign*collar
                pose[:,16+k,2] = sign*arm
            frames, _ = skeleton(joints, pose, np.zeros((3,3)), np.repeat(blade[:,None], 2, axis=1))
            points = []
            for i in range(3):
                meshes = {n: v for n,v,_,_ in snapshot(exe, frames, i, {}, volumes)}
                points.append([meshes['teres_major'+side][-73:-1] for side in ('.L','.R')])
            delta = np.diff(np.array(points)*1000., n=2, axis=0)
            self.assertLess(np.linalg.norm(delta, axis=-1).max(), 1.)  # mm/frame²

    @unittest.skipUnless(os.getenv('CMU_BVH'), 'requires three.js CMU pirouette')
    def test_extended_fan(self):
        from tempfile import TemporaryDirectory
        from tools.body.cmu_pirouette import convert

        with TemporaryDirectory() as directory:
            clip = Path(directory)/'turn.npz'
            convert(os.environ['CMU_BVH'], clip)
            pose, _, root = load_clip(clip, 'y')
        exe = Path('build/core/avatelier_motion')
        joints, parts, _ = bind(subprocess.check_output([exe,'--bind-bones'], text=True))
        volumes = bind_volumes(exe)
        # Exercise both the low rotating arm and the overhead reach.
        for index in (300, 416):
            with self.subTest(frame=index):
                frames, _ = skeleton(joints, pose[index:index+1], root[index:index+1])
                self.check_extended_fan(exe, frames, parts, volumes)

    def check_extended_fan(self, exe, frames, parts, volumes):
        meshes = {n:(v,t) for n,v,t,_ in snapshot(exe,frames,0,{},volumes)}

        def bone(prefix):
            return np.concatenate([(v @ frames[key][0,:3,:3].T + frames[key][0,:3,3])[t]
                                   for n,key,v,t,_ in parts if n.startswith(prefix)])

        ribs = bone('rib')
        for side in ('.L','.R'):
            fan, edge = [], None
            for band in ('thoracic','iliac','costal'):
                name = 'latissimus_'+band+side
                v,t = meshes[name]
                self.assertAlmostEqual(abs(_volume6(v,t))/(6*volumes[name]), 1., places=5)
                sheet = v.reshape(2,-1,9,3)
                if edge is not None:
                    np.testing.assert_allclose(edge, sheet[:,:,0], atol=1e-7)
                edge = sheet[:,:,-1]
                fan.append(v[t])
            fan = np.concatenate(fan)
            self.assertEqual(self_crossings(fan), 0, side)
            for obstacle in (ribs, bone('scapula'+side), bone('humerus'+side)):
                self.assertEqual(crossing_count(fan, obstacle), 0, side)

            name = 'teres_major'+side
            v,t = meshes[name]
            minor, faces = meshes['teres_minor'+side]
            self.assertAlmostEqual(_volume6(v,t)/(6*volumes[name]), 1., places=5)
            self.assertEqual(self_crossings(v[t]), 0, name)
            for obstacle in (fan, minor[faces], bone('scapula'+side), bone('humerus'+side)):
                self.assertEqual(crossing_count(v[t], obstacle), 0, name)

            long_head = 'triceps_long'+side
            w,r = meshes[long_head]
            self.assertAlmostEqual(abs(_volume6(w,r))/(6*volumes[long_head]), 1., places=5)
            self.assertEqual(self_crossings(w[r]), 0, long_head)
            self.assertEqual(crossing_count(w[r], v[t]), 0, long_head)

            shaft = bone('humerus'+side)
            points = shaft.reshape(-1,3)
            lateral = 'triceps_lateral'+side
            muscle, faces = meshes[lateral]
            self.assertAlmostEqual(abs(_volume6(muscle, faces))/(6*volumes[lateral]), 1., places=5)
            self.assertEqual(self_crossings(muscle[faces]), 0, lateral)
            start = points[np.linalg.norm(points-muscle[0],axis=1).argmin()]
            self.assertLess(np.linalg.norm(start-muscle[0]), 1e-6, lateral)
            surface = muscle.copy()
            surface[0] = start
            self.assertEqual(crossing_count(surface[faces], shaft, start), 0, lateral)
            for label in ('anterior', 'lateral', 'posterior'):
                head = 'deltoid_'+label+side
                p,q = meshes[head]
                self.assertAlmostEqual(_volume6(p,q)/(6*volumes[head]), 1., places=5)
                self.assertEqual(self_crossings(p[q]), 0, head)
                # Snap serialization roundoff only at the shared insertion.
                pin = points[np.linalg.norm(points-p[-1],axis=1).argmin()]
                self.assertLess(np.linalg.norm(p[-1]-pin), 1e-6, head)
                surface = p.copy()
                surface[-1] = pin
                self.assertEqual(crossing_count(surface[q], shaft, pin), 0, head)
            p,q = meshes['deltoid_posterior'+side]
            self.assertEqual(crossing_count(w[r], p[q]), 0, posterior)
            self.assertEqual(crossing_count(w[r], bone('humerus'+side)), 0, long_head)

    def test_arm_loft(self):
        # Unevenly spaced sections mimic the narrow distal taper.
        t = np.array([.07, .29, .57, .70, .91, .99])
        line = np.column_stack((.01*np.sin(np.pi*t), .15*t, .004*t**2))
        theta = np.arange(24)*np.pi/12
        rim = np.column_stack((.008*np.cos(theta), np.zeros(24), -.006*np.sin(theta)))
        rings = line[:,None] + np.sin(np.pi*t)[:,None,None]*rim
        v = np.vstack((np.zeros(3), rings.reshape(-1,3), [0., .15, .004]))
        volume = .5*np.pi*.008*.006*.15
        refined, faces = tissue_view._refine_arm_loft(v, volume)
        np.testing.assert_array_equal(refined[[0,-1]], v[[0,-1]])
        self.assertAlmostEqual(_volume6(refined,faces)/(6*volume), 1., places=6)
        edges = np.concatenate([faces[:, [j,(j+1)%3]] for j in range(3)])
        pairs, counts = np.unique(edges, axis=0, return_counts=True)
        self.assertTrue((counts == 1).all())
        np.testing.assert_array_equal(pairs, np.unique(edges[:,::-1], axis=0))
        # Interpolation should give the same surface in any rigid frame.
        from scipy.spatial.transform import Rotation
        rotation = Rotation.from_rotvec([.4, -.6, 1.2]).as_matrix()
        other, topology = tissue_view._refine_arm_loft(v @ rotation + 1., volume)
        np.testing.assert_array_equal(topology, faces)
        np.testing.assert_allclose(other, refined @ rotation + 1., atol=1e-10, rtol=0)

    def test_bind_contact_export(self):
        from tools.body.bind_shoulder import audit

        rows = list(audit(Path('build/core/avatelier_motion')))
        for side in ('.R', '.L'):
            shoulder = [row for row in rows if row[0] == side]
            self.assertEqual(len(shoulder), 6)
            for _, pairs, angle, bone, hits, depth, area in shoulder:
                self.assertTrue(np.isfinite([angle, depth, area]).all(), bone)
                self.assertGreaterEqual(min(pairs, hits, depth, area), 0)
                self.assertLess(angle, 90)
                if bone == 'humerus':
                    self.assertEqual((hits, depth, area), (0, 0., 0.))

    def test_crossing(self):
        face = np.array([[[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]]])
        cut = np.array([[[.2,.2,-1.],[.2,.2,1.],[.6,.2,1.]]])
        self.assertEqual(crossing_count(face, cut), 1)
        self.assertEqual(crossing_count(face, cut+3), 0)

    def test_self_crossings(self):
        a = [[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]]
        adjacent = [[0.,0.,0.],[1.,0.,0.],[0.,0.,1.]]
        cut = [[.2,.2,-1.],[.2,.2,1.],[.6,.2,1.]]
        self.assertEqual(self_crossings(np.array([a,adjacent])), 0)
        self.assertEqual(self_crossings(np.array([a,adjacent,cut])), 1)
        np.testing.assert_array_equal(self_crossing_pairs(np.array([a, adjacent, cut])), [[0, 2]])

    def test_native_capture_is_independent(self):
        obj = """# tissue muscle 0
o sample.R
v 0 0 0
v 1 0 0
v 0 1 0
v 0 0 1
f 1 3 2
f 1 2 4
f 1 4 3
f 2 3 4
"""
        native = {}
        with patch.object(tissue_view, '_restore', side_effect=lambda v, *args: v+1):
            parts = tissue_view._decode_tissues(obj, {}, {'sample.R': 1./6}, native_meshes=native)
        _, replay, faces, _ = parts[0]
        raw, original = native['sample.R']
        np.testing.assert_array_equal(raw[0], [0., 0., 0.])
        np.testing.assert_array_equal(replay, raw+1)
        self.assertFalse(np.shares_memory(raw, replay))
        self.assertFalse(np.shares_memory(original, faces))

    def test_shared_attachment(self):
        face = np.array([[[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]]])
        other = np.array([[[0.,0.,0.],[.3,.1,1.],[.1,.3,1.]]])
        self.assertEqual(crossing_count(face,other), 1)
        self.assertEqual(crossing_count(face,other,face[0,0]), 0)
        other[0,2,2] = -1.
        self.assertEqual(crossing_count(face,other,face[0,0]), 1)

    def check_long_head(self, clip, up, frame):
        exe = Path('build/core/avatelier_motion')
        joints, parts, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        volumes = bind_volumes(exe)
        pose, _, root = load_clip(clip, up)
        frames, _ = skeleton(joints, pose[frame:frame+1], root[frame:frame+1])
        meshes = {n:(v,t) for n,v,t,_ in snapshot(exe, frames, 0, {}, volumes)}
        for side in ('.L', '.R'):
            name = 'triceps_long'+side
            v,t = meshes[name]
            centres = v[1:-1].reshape(6, 24, 3).mean(axis=1)
            segments = np.diff(np.vstack([v[0], centres, v[-1]]), axis=0)
            segments /= np.linalg.norm(segments, axis=1, keepdims=True)
            cosines = (segments[:-1]*segments[1:]).sum(axis=1)
            # Regression limit for these upright and forward-reaching poses.
            self.assertGreater(cosines.min(), np.cos(np.deg2rad(35)), (name, frame))
            self.assertAlmostEqual(abs(_volume6(v,t))/(6*volumes[name]), 1., places=5)
            self.assertEqual(self_crossings(v[t]), 0, name)
            for bone in ('scapula', 'humerus'):
                key,p,q = next((k,x,y) for n,k,x,y,_ in parts if n == bone+side)
                transform = frames[key][0]
                obstacle = p[q] @ transform[:3,:3].T + transform[:3,3]
                self.assertEqual(crossing_count(v[t], obstacle), 0, (name, bone))
            for neighbour in ('teres_major', 'teres_minor', 'deltoid_posterior',
                              'triceps_medial', 'triceps_lateral'):
                p,q = meshes[neighbour+side]
                shared = v[-1] if neighbour.startswith('triceps_') else None
                self.assertEqual(crossing_count(v[t], p[q], shared), 0, (name, neighbour))

    @unittest.skipUnless(os.getenv('AMASS_NPZ'), 'requires AMASS')
    def test_seated_long_head(self):
        self.check_long_head(os.environ['AMASS_NPZ'], 'z', 200)

    @unittest.skipUnless(os.getenv('GAIT_GRF'), 'requires OpenSim gait')
    def test_walking_long_head(self):
        self.check_long_head(os.environ['GAIT_GRF'], 'y', 40)

    @unittest.skipUnless(os.getenv('SQUAT_NPZ'), 'requires OpenCap squat')
    def test_squat_long_head(self):
        self.check_long_head(os.environ['SQUAT_NPZ'], 'y', 24)
        self.check_long_head(os.environ['SQUAT_NPZ'], 'y', 96)

    def check_latissimus(self, path, up):
        exe = Path('build/core/avatelier_motion')
        joints, parts, _ = bind(subprocess.check_output([exe,'--bind-bones'], text=True))
        pose, _, root = load_clip(path,up)
        frames, _ = skeleton(joints,pose[:1],root[:1])
        meshes = snapshot(exe,frames,0,{})
        for side in ('.L','.R'):
            fan = np.concatenate([v[t] for name,v,t,_ in meshes
                                  if name.startswith('latissimus_') and name.endswith(side)])
            self.assertEqual(self_crossings(fan), 0, side)
            slips = np.concatenate([v[t] for name,v,t,_ in meshes
                                    if name.startswith('serratus_anterior_') and name.endswith(side)])
            self.assertEqual(crossing_count(fan, slips), 0, side)
            blade, faces = next((p,g) for n,_,p,g,_ in parts if n=='scapula'+side)
            transform = frames['scapula'+side][0]
            blade_world = blade[faces] @ transform[:3,:3].T + transform[:3,3]
            self.assertEqual(crossing_count(fan, blade_world), 0, side)

    @unittest.skipUnless(os.getenv('AMASS_NPZ'), 'requires AMASS')
    def test_seated_fan(self):
        self.check_latissimus(os.environ['AMASS_NPZ'],'z')

    @unittest.skipUnless(os.getenv('GAIT_GRF'), 'requires OpenSim gait')
    def test_walking_fan(self):
        self.check_latissimus(os.environ['GAIT_GRF'],'y')

    @unittest.skipUnless(os.getenv('SQUAT_NPZ'), 'requires OpenCap squat')
    def test_reach(self):
        exe = Path('build/core/avatelier_motion')
        joints, parts, _ = bind(subprocess.check_output([exe,'--bind-bones'],text=True))
        volumes = bind_volumes(exe)
        pose, _, root = load_clip(os.environ['SQUAT_NPZ'], 'y')
        ids = [0,45,96]
        frames, _ = skeleton(joints,pose[ids],root[ids])
        ribs = np.concatenate([v[t] for name,_,v,t,_ in parts if name.startswith('rib')])
        for i, frame in enumerate(ids):
            activation = dict.fromkeys(volumes, float(i==2))
            meshes = {n:(v,t) for n,v,t,_ in snapshot(exe,frames,i,activation,volumes)}
            chest = frames['upper_chest'][i]
            for side in ('.L','.R'):
                fan, previous = [], None
                for band in ('thoracic','iliac','costal'):
                    name = 'latissimus_'+band+side
                    v,t = meshes[name]
                    sheet = v.reshape(2,-1,9,3)
                    if previous is not None:
                        np.testing.assert_allclose(previous, sheet[:,:,0], atol=1e-7)
                    previous = sheet[:,:,-1]
                    self.assertAlmostEqual(abs(_volume6(v,t))/(6*volumes[name]), 1., places=5)
                    fan.append((v[t]-chest[:3,3])@chest[:3,:3])
                self.assertEqual(self_crossings(np.concatenate(fan)),0,(frame,side))
                self.assertEqual(crossing_count(np.concatenate(fan),ribs),0,(frame,side))
                slips = np.concatenate([(v[t]-chest[:3,3])@chest[:3,:3]
                                        for n,(v,t) in meshes.items()
                                        if n.startswith('serratus_anterior_') and n.endswith(side)])
                self.assertEqual(crossing_count(np.concatenate(fan),slips),0,(frame,side))
