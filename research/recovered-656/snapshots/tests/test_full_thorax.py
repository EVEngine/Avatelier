"""Anterior crossings of the posterior muscle sheet against display ribs."""
import os
from pathlib import Path
import subprocess
import unittest

import numpy as np
from scipy.spatial import cKDTree

from tools.body.full_body import bind, load_clip, skeleton
from tools.body.tissue_view import bind_volumes, snapshot, _volume6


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
    def test_crossing(self):
        face = np.array([[[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]]])
        cut = np.array([[[.2,.2,-1.],[.2,.2,1.],[.6,.2,1.]]])
        self.assertEqual(crossing_count(face, cut), 1)
        self.assertEqual(crossing_count(face, cut+3), 0)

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
                self.assertEqual(crossing_count(np.concatenate(fan),ribs),0,(frame,side))
                slips = np.concatenate([(v[t]-chest[:3,3])@chest[:3,:3]
                                        for n,(v,t) in meshes.items()
                                        if n.startswith('serratus_anterior_') and n.endswith(side)])
                self.assertEqual(crossing_count(np.concatenate(fan),slips),0,(frame,side))
