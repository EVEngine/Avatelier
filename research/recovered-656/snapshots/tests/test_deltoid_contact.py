"""Geometric invariants for the experimental, offline contact solve."""
import unittest

import numpy as np
from scipy.spatial import ConvexHull

from tools.body.deltoid_contact import _inside, coupled_deltoids
from tools.body.tissue_view import _volume6
from tools.body.mesh_crossings import self_crossings


def loft():
    t = np.arange(1, 11)[:, None]*np.pi/11
    u = np.arange(24)*np.pi/12
    rings = np.stack(np.broadcast_arrays(.02*np.sin(t)*np.cos(u),
                                         .08*np.cos(t), .02*np.sin(t)*np.sin(u)), axis=2)
    v = np.vstack(([0., .08, 0.], rings.reshape(-1, 3), [0., -.08, 0.]))
    hull = ConvexHull(v)
    f = hull.simplices.copy()
    a, b, c = v[f].transpose(1, 0, 2)
    reverse = (np.cross(b-a, c-a)*a).sum(1) < 0.
    f[reverse] = f[reverse, ::-1]
    return v, f


class Contact(unittest.TestCase):
    def test_shared_contact_preserves_input_anchors_and_volume(self):
        v, f = loft()
        parts = {}
        for side, spacing in [('.L', .034), ('.R', .06)]:
            for i, name in enumerate(('anterior', 'lateral', 'posterior')):
                parts['deltoid_'+name+side] = (v+[0., 0., (i-1)*spacing], f)
        original = {k: p.copy() for k, (p, _) in parts.items()}
        result = coupled_deltoids(parts)
        for key, (p, faces) in result.items():
            np.testing.assert_array_equal(original[key], parts[key][0])
            np.testing.assert_array_equal(original[key][[0, -1]], p[[0, -1]])
            if key.endswith('.R'):
                np.testing.assert_array_equal(original[key], p)
            self.assertEqual(self_crossings(p[faces]), 0)
            self.assertAlmostEqual(_volume6(p, faces)/_volume6(original[key], faces), 1., places=6)
        for name in ('anterior', 'posterior'):
            key = 'deltoid_'+name+'.L'
            middle = 'deltoid_lateral.L'
            before = _inside(original[key], original[middle][f]).sum()
            after = _inside(result[key][0], result[middle][0][f]).sum()
            self.assertGreater(before, 0)
            self.assertLess(after, before)

    def test_window_reacts_to_embedded_neighbour(self):
        from tools.body.deltoid_contact import contact_window

        v, f = loft()
        frames = []
        for shift in (0., .002, .005):
            m = {}
            for side in ('.L', '.R'):
                for i, name in enumerate(('posterior', 'lateral', 'anterior', 'infraspinatus',
                                          'teres_minor', 'triceps_long', 'triceps_lateral')):
                    m[name+side] = (v+[i*.08, 0., 0.], f)
            # Only the smaller surface has samples inside the other.
            m['teres_minor.R'] = (.2*v+[.01+shift, 0., 0.], f)
            frames.append(m)
        key = 'deltoid_posterior.R'
        obstacle = 'teres_minor.R'
        self.assertFalse(_inside(v, frames[0][obstacle][0][f]).any())
        solved = contact_window(frames, iterations=2)
        backward = contact_window(frames[::-1], iterations=2)
        for m, result, reverse in zip(frames, solved, backward[::-1]):
            p = result[key][0]
            np.testing.assert_array_equal(v, m[key][0])
            np.testing.assert_array_equal(v, result['deltoid_posterior.L'][0])
            np.testing.assert_array_equal(p[[0, -1]], v[[0, -1]])
            np.testing.assert_allclose(p, reverse[key][0], atol=1e-10)
            self.assertLess(p[:, 0].mean(), v[:, 0].mean())
            self.assertAlmostEqual(_volume6(p, f)/_volume6(v, f), 1., places=6)
        with self.assertRaises(ValueError):
            contact_window(frames[:2])


@unittest.skipUnless(__import__('importlib.util', fromlist=['find_spec']).find_spec('manifold3d'),
                     'optional manifold3d contact audit')
class SolidContact(unittest.TestCase):
    def test_shape_gradient_matches_ring_motion(self):
        from tools.body.shoulder_contact import _gradient, _overlap, _solid

        v, f = loft()
        a = _solid(v, f, 10)
        b = _solid(v+[.013, .006, .014], f, 10)
        mesh, volume = _overlap(a, b)
        self.assertGreater(volume, 0.)
        owners = {a.original_id(): 0, b.original_id(): 1}
        gradient = _gradient(mesh, owners, 10)
        for j in (3, 5, 7):
            w = v.copy()
            w[1:-1].reshape(10, 24, 3)[j, :, 0] += 1e-7
            changed = _overlap(_solid(w, f, 10), b)[1]
            self.assertAlmostEqual((changed-volume)/1e-4, gradient[0, j, 0], delta=.01)

    def test_both_lofts_move_and_poles_stay_fixed(self):
        from tools.body.shoulder_contact import _solve, _overlap, _solid

        v, f = loft()
        row = [(v, f), (v+[.033, .003, .006], f)]
        wall = _solid(v+[-.038, .004, .001], f)
        before = [_solid(*entry) for entry in row]
        result = _solve([row]*3, [[wall]]*3, 4)
        for sample in result:
            after = [_solid(*entry) for entry in sample]
            self.assertLess(_overlap(*after)[1], _overlap(*before)[1])
            self.assertLess(_overlap(after[0], wall)[1], _overlap(before[0], wall)[1])
            for (original, _), (moved, faces) in zip(row, sample):
                np.testing.assert_array_equal(original[[0, -1]], moved[[0, -1]])
                self.assertGreater(np.linalg.norm(original-moved), 1e-5)
                self.assertEqual(self_crossings(moved[faces]), 0)
                self.assertAlmostEqual(_volume6(moved, faces)/_volume6(original, faces), 1., places=6)

    def test_span_projection_penalizes_stretch_and_respects_rotation(self):
        from tools.body.shoulder_contact import _relax_spans

        v, _ = loft()
        delta = np.zeros((10, 3))
        np.testing.assert_allclose(_relax_spans(v, delta), delta, atol=1e-12)
        delta[0, 1] = -3.
        adjusted = _relax_spans(v, delta)
        self.assertLess(abs(adjusted[0, 1]), 3.)
        self.assertLess(adjusted[1, 1], 0.)
        rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        np.testing.assert_allclose(_relax_spans(v@rotation+.25, delta@rotation),
                                   adjusted@rotation, atol=1e-10)

    def test_flexible_contact_gradient(self):
        from tools.body.section_modes import MODES
        from tools.body.shoulder_contact import _gradient, _overlap, _solid

        v, f = loft()
        # Break coplanar ties so the finite difference uses the same
        # triangulation on both sides of the perturbation.
        v += np.random.default_rng(1).normal(size=v.shape)*1e-5
        a = _solid(v, f, 10, flexible=True)
        b = _solid(v+[.013, .006, .014], f)
        common, volume = _overlap(a, b)
        grad = _gradient(common, {a.original_id(): 0}, 30).reshape(10, 3, 3)
        for mode in range(2):
            for axis in range(3):
                w = v.copy()
                w[1:-1].reshape(10, 24, 3)[5, :, axis] += MODES[:, mode]*1e-7
                changed = _overlap(_solid(w, f, 10, flexible=True), b)[1]
                self.assertAlmostEqual((changed-volume)/1e-4, grad[5, mode+1, axis], delta=.01)

    def test_section_fit_preserves_poles_and_whole_volume(self):
        from tools.body.shoulder_contact import _candidate
        from tools.body.section_modes import section_metrics

        v, f = loft()
        displacement = np.zeros((10, 9))
        displacement[4:6, 3:6] = [-2., 1., 0.]
        w, _ = _candidate((v, f), displacement, abs(_volume6(v, f))/6)
        np.testing.assert_array_equal(w[[0, -1]], v[[0, -1]])
        area_min, area_max, tilt = section_metrics(v, w)
        self.assertAlmostEqual(area_min, area_max, places=8)
        self.assertGreater(tilt, 1.)
        self.assertAlmostEqual(_volume6(v, f)/_volume6(w, f), 1., places=6)


class SectionModes(unittest.TestCase):
    def test_rotation_area_and_translation(self):
        from tools.body.section_modes import deform_sections, limit_modes, area_vectors

        v, _ = loft()
        rings = v[1:-1].reshape(10, 24, 3)*1000.
        control = np.zeros((10, 3, 3))
        control[:, 0] = [1., 2., 3.]
        control[:, 1] = [-6., 3., 0.]
        control[:, 1:] = limit_modes(rings, control[:, 1:])
        moved = deform_sections(rings, control)
        np.testing.assert_allclose(moved.mean(1), rings.mean(1)+control[:, 0], atol=1e-11)
        np.testing.assert_allclose(np.linalg.norm(area_vectors(moved), axis=1),
                                   np.linalg.norm(area_vectors(rings), axis=1))
        self.assertLess(np.ptp(moved[5, :, 0]), np.ptp(rings[5, :, 0]))
        self.assertGreater(np.ptp(moved[5, :, 2]), np.ptp(rings[5, :, 2]))
        rotation = np.array([[0., 1., 0.], [0., 0., 1.], [1., 0., 0.]])
        np.testing.assert_allclose(deform_sections(rings@rotation, control@rotation),
                                   moved@rotation, atol=1e-11)

    def test_reversed_section_is_rejected(self):
        from tools.body.section_modes import deform_sections

        v, _ = loft()
        control = np.zeros((10, 3, 3))
        control[5, 1, 0] = -40.
        self.assertIsNone(deform_sections(v[1:-1].reshape(10, 24, 3)*1000., control))
