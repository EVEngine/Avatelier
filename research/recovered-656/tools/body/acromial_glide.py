"""Offline SC elevation with bounded AC glide on exported bone surfaces."""
import numpy as np
from scipy.spatial.transform import Rotation

from scipy.optimize import brentq

from .full_body import apply, pivot
from .scapula_clearance import clearance, surface


def envelope(lower, weight):
    """Minimize squared correction plus weighted squared first differences."""
    if weight < 0 or not np.isfinite(weight):
        raise ValueError('Expected finite nonnegative temporal weight')
    x = np.array(lower, dtype=float)
    if not weight:
        return x
    for _ in range(200):
        grad = x.copy()
        delta = weight*np.diff(x)
        grad[:-1] -= delta
        grad[1:] += delta
        y = np.maximum(lower, x-grad/(1+4*weight))
        if np.max(abs(y-x), initial=0.) < 1e-9:
            return y
        x = y
    raise RuntimeError('Temporal envelope did not converge')


def glide(joints, parts, frames, *, weight=0., gap_mm=.25, limit_mm=4., share=False):
    """Return new frames and bilateral AC offsets in mm, preserving the SC pivot.

    Use weight > 0 only for uniformly sampled consecutive frames. Fail closed
    if the sampled elevation arc cannot resolve contact within the glide budget.
    With share enabled, allow a small blade turn about the GH centre when
    isolated elevation fails. This preserves the humeral head position.
    Trial limits describe the display mesh, not physiological measurements.
    """
    if not (0 < gap_mm < limit_mm):
        raise ValueError('Invalid separation or travel budget')
    meshes = {k: (v, f) for k, _, v, f, _ in parts}
    result, offsets = frames.copy(), {}
    for side, sign in (('.L', 1), ('.R', -1)):
        key = 'clavicle'+side
        sc = joints[key]
        ac = joints['shoulder'+side] + joints['crown'][1]/1.75*np.array([-.011*sign,.020,-.018])
        arm = ac-sc
        radius = np.linalg.norm(arm[:2])
        c, b = frames[key], frames['scapula'+side]
        collar = surface([meshes[key]])
        blade = surface([meshes['scapula'+side]])
        rel = np.linalg.solve(b, c)
        lower = np.zeros(len(c))

        gh = joints['shoulder'+side]
        turns = np.zeros(len(c))

        def gap(i, angle, turn=0.):
            r = Rotation.from_euler('z', sign*angle)
            t = rel[i,:3,3] + rel[i,:3,:3] @ (sc-r.apply(sc))
            rotation = Rotation.from_matrix(rel[i,:3,:3])*r
            if turn:
                inv = Rotation.from_euler('z', -sign*turn)
                rotation = inv*rotation
                t = gh + inv.apply(t-gh)
            return clearance(collar, blade, rotation, t)

        bound = 2*np.arcsin(limit_mm*.001/(2*radius))
        def capacity(i, turn):
            if not turn:
                return bound
            target = gh + Rotation.from_euler('z', sign*turn).apply(ac-gh)

            def residual(angle):
                point = sc + Rotation.from_euler('z', sign*angle).apply(arm)
                return np.linalg.norm(rel[i,:3,:3] @ point + rel[i,:3,3] - target)*1000 - limit_mm

            if residual(0.) >= 0:
                raise ValueError('Blade turn exceeds travel budget')
            return bound if residual(bound) <= 0 else brentq(residual, 0., bound)

        for i in range(len(c)):
            if gap(i, 0.) >= gap_mm:
                continue
            lo = 0.
            for hi in np.linspace(bound/8, bound, 8):
                if gap(i, hi) >= gap_mm:
                    break
                lo = hi
            else:
                if not share:
                    raise ValueError(f'No feasible SC lift for {key} sample {i}')
                # Minimize extra blade rotation at the available lift.
                left = 0.
                for right in np.deg2rad(np.arange(.25, 2.01, .25)):
                    if gap(i, capacity(i, right), right) >= gap_mm:
                        break
                    left = right
                else:
                    raise ValueError(f'No feasible shared lift for {key} sample {i}')
                for _ in range(10):
                    mid = (left+right)*.5
                    if gap(i, capacity(i, mid), mid) >= gap_mm:
                        right = mid
                    else:
                        left = mid
                turns[i] = right
                lower[i] = bound
                continue
            for _ in range(10):
                mid = (lo+hi)*.5
                if gap(i, mid) >= gap_mm:
                    hi = mid
                else:
                    lo = mid
            lower[i] = hi
        angles = envelope(lower, weight)
        turns = envelope(turns, weight)
        if turns.any():
            rotated = pivot(b, gh, Rotation.from_euler('z', sign*turns[:,None]).as_matrix())
            b = result['scapula'+side] = np.where((turns > 0)[:,None,None], rotated, b)
            for i in np.flatnonzero(turns):
                angles[i] *= capacity(i, turns[i])/bound
        for i in np.flatnonzero((angles > lower) | (turns > 0)):
            if gap(i, angles[i], turns[i]) < gap_mm:
                raise ValueError(f'Temporal smoothing violated contact at {key} sample {i}')
        moved = pivot(c, sc, Rotation.from_euler('z', sign*angles[:,None]).as_matrix())
        result[key] = np.where((angles > 0)[:,None,None], moved, c)
        offsets[side] = np.linalg.norm(apply(result[key], ac)-apply(b, ac), axis=1)*1000
        if np.any(offsets[side] > limit_mm + 1e-7):
            raise ValueError('Actual AC travel exceeds budget')
    return result, offsets
