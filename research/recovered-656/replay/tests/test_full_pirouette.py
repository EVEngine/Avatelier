"""CMU source-channel and calibration regression checks."""
import os
from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from tools.body.cmu_pirouette import convert
from tools.body.full_body import load_clip


class Pirouette(unittest.TestCase):
    def test_delayed_clearance_after_mass_apex(self):
        from tools.body.floor_contact import flight_path

        for fps in (60., 120.):
            t = np.arange(-int(fps/2), int(fps/2)+1)/fps
            centre = np.column_stack((t, 1.-4.3*t*t, .2*t))
            lift = np.maximum(0., 1.-np.abs(t-.09)/.08)
            height = np.column_stack((.03+.07*lift, np.full_like(t, .20)))
            phase, _ = flight_path(centre, height, fps)
            self.assertGreater(phase[np.argmin(abs(t-.09))], .9)
            np.testing.assert_array_equal(phase[abs(t) > .25], 0.)
            # A raised swing foot alone is insufficient.
            height[:, 0] = .03
            np.testing.assert_array_equal(flight_path(centre, height, fps)[0], 0.)
            # A step up without a return to stance is not a short hop.
            height[t > .05, 0] = .1
            np.testing.assert_array_equal(flight_path(centre, height, fps)[0], 0.)

    def test_flight_requires_ballistic_motion_and_clearance(self):
        from tools.body.floor_contact import flight_path

        for fps in (60., 120.):
            t = np.arange(-int(fps/2), int(fps/2)+1)/fps
            y = np.maximum(.2-4.905*t*t, 0.)
            centre = np.column_stack((t, 1.+y, .2*t))
            height = np.column_stack((y, y))
            phase, target = flight_path(centre, height, fps)
            middle = np.abs(t) < .1
            np.testing.assert_allclose(phase[middle], 1.)
            np.testing.assert_allclose(target[middle], centre[middle], atol=1e-10)
            np.testing.assert_array_equal(phase[np.abs(t) > .25], 0.)
            planted = height.copy()
            planted[:, 1] = 0.
            np.testing.assert_array_equal(flight_path(centre, planted, fps)[0], 0.)
            centre[:, 1] = 1.+.03*np.cos(5*t)
            np.testing.assert_array_equal(flight_path(centre, height, fps)[0], 0.)

    @unittest.skipUnless(os.getenv('CMU_BVH') and Path('build/core/avatelier_motion').exists(),
                         'requires CMU and display rig')
    def test_pirouette_airborne_interval(self):
        import subprocess
        from tools.body.full_body import bind, skeleton
        from tools.body.core_dynamics import solve
        from tools.body.floor_contact import sole_motion

        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)/'cmu.npz'
            convert(os.environ['CMU_BVH'], clip)
            pose, fps, root = load_clip(clip, 'y')
        exe = Path('build/core/avatelier_motion')
        joints, parts, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
        fitted, corrected, diag = solve(joints, pose[:90], fps, root[:90], exe.parent,
                                         floor_parts=parts)
        frames, _ = skeleton(joints, fitted, corrected)
        height, _ = sole_motion(parts, frames, fps)
        self.assertGreaterEqual(height.min(), -1e-9)
        self.assertGreater(height[18].min(), .06)
        self.assertEqual(diag['flight_weight'][18], 1.)
        self.assertEqual(diag['flight_weight'][55], 0.)
        reaction = diag['ankle.L_ground_N'] + diag['ankle.R_ground_N']
        np.testing.assert_array_equal(reaction[12:31], 0.)
        self.assertGreater(reaction[42:60].max(), 700.)

    def test_turn_filter_preserves_uniform_spin(self):
        from tools.body.floor_contact import smooth_turn

        fps = 120.
        time = np.arange(121)/fps
        pose = np.zeros((len(time), 22, 3))
        pose[:, 0] = Rotation.from_euler('y', 9.*time).as_rotvec()
        root = time[:, None]*[.1, .2, -.4]
        smooth, shifted = smooth_turn(pose, root, fps)
        np.testing.assert_allclose(smooth, pose, atol=1e-12)
        np.testing.assert_allclose(shifted, root, atol=1e-12)
        pose[60, [4, 16], 0] = .1
        smooth, _ = smooth_turn(pose, root, fps)
        self.assertLess(smooth[60, 4, 0], .04)
        np.testing.assert_array_equal(smooth[:, 16], pose[:, 16])
        pose[:, 0] = 0.
        np.testing.assert_array_equal(smooth_turn(pose, root, fps)[0], pose)

    @unittest.skipUnless(os.getenv('CMU_BVH'), 'requires three.js CMU pirouette')
    def test_transfer(self):
        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)/'cmu.npz'
            convert(os.environ['CMU_BVH'], clip)
            pose, fps, root = load_clip(clip, 'y')
        self.assertEqual(pose.shape, (591,22,3))
        self.assertAlmostEqual(fps, 120., places=3)
        np.testing.assert_allclose(root[0], 0.)
        self.assertLess(np.linalg.norm(root[1]), .02)
        pelvis = Rotation.from_rotvec(pose[:2,0])
        self.assertLess((pelvis[0].inv()*pelvis[1]).magnitude(), np.deg2rad(1))
        for joint, sign, peak in [(16,1,117.55), (17,-1,148.09)]:
            arm = Rotation.from_rotvec(pose[:,joint-3])*Rotation.from_rotvec(pose[:,joint])
            elevation = np.rad2deg(np.arccos(-arm.apply([sign,0,0])[:,1]))
            self.assertAlmostEqual(elevation.max(), peak, delta=.02)

    @unittest.skipUnless(os.getenv('CMU_BVH') and Path('build/core/avatelier_hip_tracking').exists(),
                         'requires CMU and built hip controller')
    def test_fast_hip_start(self):
        from tools.body.core_hip import solve
        from tools.body.full_tracking import errors_deg, offline_track

        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)/'cmu.npz'
            convert(os.environ['CMU_BVH'], clip)
            pose, fps, _ = load_clip(clip, 'y')
        solved, _ = solve(offline_track(pose, fps), fps, Path('build/core'))
        error = errors_deg(pose[:,2], solved[:,2])
        self.assertLess(np.sqrt(np.mean(error**2)), 2.)
        self.assertLess(error.max(), 16.)

    def test_pronation_preserves_hand_and_wrist_centre(self):
        from tools.body.cmu_pirouette import share_pronation
        elbow = Rotation.from_euler('ZYX', [[10,30,5], [30,60,-8]], degrees=True)
        wrist = Rotation.from_euler('ZYX', [[20,15,155], [10,5,165]], degrees=True)
        forearm, hand = share_pronation(elbow, wrist)
        np.testing.assert_allclose((forearm*hand).as_matrix(), (elbow*wrist).as_matrix(), atol=1e-12)
        np.testing.assert_allclose(forearm.apply([-1,0,0]), elbow.apply([-1,0,0]), atol=1e-12)
        self.assertLess(hand.magnitude().max(), np.deg2rad(100))

    @unittest.skipUnless(os.getenv('CMU_BVH') and Path('build/core/avatelier_motion').exists(),
                         'requires CMU and display rig')
    def test_floor_contact(self):
        import subprocess
        from tools.body.full_body import bind, skeleton
        from tools.body.floor_contact import register_floor, sole_motion

        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)/'cmu.npz'
            convert(os.environ['CMU_BVH'], clip)
            pose, fps, root = load_clip(clip, 'y')
        rig = subprocess.check_output(['build/core/avatelier_motion','--bind-bones'], text=True)
        joints, parts, _ = bind(rig)
        frames, _ = skeleton(joints, pose, root)
        before, velocity = sole_motion(parts, frames, fps)
        corrected = register_floor(parts, frames, root, fps)
        result, _ = skeleton(joints, pose, corrected)
        after, adjusted = sole_motion(parts, result, fps)
        self.assertGreaterEqual(after.min(), -1e-9)
        self.assertLess(np.median(after.min(1)), .005)
        np.testing.assert_allclose(after[:,1]-after[:,0], before[:,1]-before[:,0], atol=1e-10)
        def horizontal(v):
            return np.linalg.norm(v[400:,:,[0,2]], axis=2).mean()
        self.assertLess(horizontal(adjusted), horizontal(velocity))

        supported = stabilize_support(parts, result, xyz, pose, fps)
        aligned, _ = skeleton(joints, supported, corrected)
        for key in ('ankle.L','ankle.R'):
            np.testing.assert_allclose(result[key][:,:3,:3], aligned[key][:,:3,:3], atol=1e-10)
        for joint in (1,2):
            delta = Rotation.from_rotvec(pose[:,joint]).inv()*Rotation.from_rotvec(supported[:,joint])
            self.assertLessEqual(delta.magnitude().max(), .14+1e-10)
        registered = register_floor(parts, aligned, corrected, fps)
        final, _ = skeleton(joints, supported, registered)
        height, speed = sole_motion(parts, final, fps)
        self.assertGreaterEqual(height.min(), -1e-9)
        def turning(v):
            return np.linalg.norm(v[195:265,0][:,[0,2]],axis=1).mean()
        self.assertLess(turning(speed), turning(adjusted))

        # Evaluate the same intervals to avoid improving the score by
        # shifting difficult frames out of the near-ground selection.
        from tools.body.floor_contact import smooth_stance_ankles
        filtered = smooth_stance_ankles(parts, frames, pose, fps)
        np.testing.assert_array_equal(filtered[:, :7], pose[:, :7])
        np.testing.assert_array_equal(filtered[:, 9:], pose[:, 9:])
        filtered_frames, points = skeleton(joints, filtered, root)
        revised = stabilize_support(parts, filtered_frames, points, filtered, fps)
        aligned, _ = skeleton(joints, revised, root)
        registered = register_floor(parts, aligned, root, fps)
        final, _ = skeleton(joints, revised, registered)
        new_height, new_speed = sole_motion(parts, final, fps)
        self.assertGreaterEqual(new_height.min(), -1e-9)
        self.assertLess(turning(new_speed), turning(speed))
        def peak(v):
            return np.linalg.norm(v[195:265,0][:,[0,2]],axis=1).max()
        self.assertLess(peak(new_speed), peak(speed))
