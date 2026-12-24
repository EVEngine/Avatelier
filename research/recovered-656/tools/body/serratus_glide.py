"""Offline costal sliding of 24-point serratus lofts, in thorax-local mm.

Use consecutive, uniformly sampled frames. The two poles are prescribed by
the rib and scapula. Interior rings are reconstructed from the bind loft
to avoid propagating discontinuous pointwise wrapping into the optimizer.
"""
import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .tissue_view import _restore, _volume6


def _bounds(x, triangles, direction):
    """Sample the lateral rib envelope along a transverse direction.

    Each contact supplies a lower bound to both incident rings. At a fixed
    pole the free ring must absorb the full correction by interpolation.
    These are sampled constraints, not a guarantee of mesh separation.
    """
    axis = x[-1] - x[0]
    axis /= np.linalg.norm(axis)
    out = np.array(direction, dtype=float)
    out -= axis*out.dot(axis)
    if np.linalg.norm(out) < 1e-6:
        raise ValueError('Contact direction parallel to slip')
    out /= np.linalg.norm(out)
    basis = np.stack([axis, np.cross(out, axis), out], 1)
    bone = (triangles-x[0]) @ basis
    x = (x-x[0]) @ basis
    rings = x[1:-1].reshape(-1, 24, 3)
    ends = np.repeat(x[[0, -1], None], 24, axis=1)
    loft = np.concatenate([ends[:1], rings, ends[1:]])
    steps = 5
    t = np.arange(steps)/steps
    samples = loft[:-1, None] + t[None, :, None, None]*np.diff(loft, axis=0)[:, None]
    mid = (samples+np.roll(samples, 1, axis=2))*.5
    p = np.concatenate([samples, mid], axis=2).reshape(-1, 3)
    lo, hi = bone[:, :, :2].min(1), bone[:, :, :2].max(1)
    keep = ((lo <= p[:, :2].max(0)) & (hi >= p[:, :2].min(0))).all(1)
    if not keep.any():
        return np.zeros(len(rings)), out
    lo, hi = lo[keep], hi[keep]
    near = cKDTree(p[:, :2]).query_ball_point((lo+hi)*.5, np.linalg.norm(hi-lo, axis=1)*.5)
    i = np.concatenate(near).astype(int)
    j = np.repeat(np.arange(len(near)), [len(r) for r in near])
    a, u, v = bone[keep][j].transpose(1, 0, 2)
    u, v, q = u-a, v-a, p[i]-a

    def det(a, b):
        return a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]

    d = det(u, v)
    d[abs(d) < 1e-12] = np.nan
    h, k = det(q, v)/d, det(u, q)/d
    mask = (h >= 0) & (k >= 0) & (h+k <= 1)
    depth = (h*u[:, 2]+k*v[:, 2]-q[:, 2])[mask]
    r = i[mask]//48
    count = (len(rings)+1)*steps
    weight = np.minimum(1, np.minimum(r, count-r)/steps)
    need = np.zeros(count+1)
    free = weight > 0
    np.maximum.at(need, r[free], depth[free]/weight[free]+.25)
    return np.array([max(need[i-steps+1:i+steps]) for i in range(steps, count, steps)]), out


def _smooth(lower):
    """Penalize displacement and differences across time and along the slip."""
    def objective(x):
        z = x.reshape(lower.shape)
        value = (z*z).sum()
        g = z.copy()
        for arr, grad, weight in [(z, g, 10.), (z.T, g.T, 1.)]:
            diff = np.diff(arr, axis=0)
            value += weight*(diff**2).sum()
            grad[1:] += weight*diff
            grad[:-1] -= weight*diff
        return value*.5, g.ravel()

    result = minimize(objective, lower.ravel(), method='L-BFGS-B', jac=True,
                      bounds=[(v, None) for v in lower.ravel()])
    if not result.success:
        raise ValueError(result.message)
    return result.x.reshape(lower.shape)


def slide(rest, faces, poles, ribs, sign, blades=None):
    """Return T x V x 3 vertices. ribs is a fixed array of triangles."""
    if (rest.shape != (242, 3) or poles.ndim != 3 or poles.shape[1:] != (2, 3)
            or not len(poles) or sign not in (-1, 1)):
        raise ValueError('Expected a serratus loft and a nonempty sequence of pole pairs')
    volume = abs(_volume6(rest, faces))/6
    bind = rest[-1]-rest[0]
    trajectory = []
    for start, end in poles:
        chord = end-start
        if min(np.linalg.norm(bind), np.linalg.norm(chord)) < 1e-6:
            raise ValueError('Collapsed slip')
        rotation, _ = Rotation.align_vectors(chord, bind)
        t = (rest-rest[0]) @ bind / np.dot(bind, bind)
        x = start + rotation.apply(rest-rest[0]) + t[:, None]*(chord-rotation.apply(bind))
        x[[0, -1]] = start, end
        trajectory.append(_restore(x, faces, 0, volume))
    result = np.array(trajectory)
    lower, direction = zip(*(_bounds(x, ribs, [sign, 0., 0.]) for x in result))
    shift = np.repeat(_smooth(np.asarray(lower)), 24, axis=1)
    result[:, 1:-1] += shift[:, :, None]*np.asarray(direction)[:, None]
    if blades is not None:
        # The serratus lies anterior to the scapula. A projection through
        # the attachment itself can hit the opposite edge of the blade.
        # Limit extrapolation to one distal section spacing.
        lower, direction = zip(*(_bounds(x, blade, [0., 0., 1.])
                                 for x, blade in zip(result, blades, strict=True)))
        spacing = np.linalg.norm(rest[-25:-1].mean(0)-rest[-1])
        shift = np.repeat(_smooth(np.minimum(lower, spacing)), 24, axis=1)
        result[:, 1:-1] += shift[:, :, None]*np.asarray(direction)[:, None]
    return np.stack([_restore(x, faces, 0, volume) for x in result])


def _centres(x):
    rings = x[1:-1].reshape(-1, 24, 3)
    return np.vstack((x[0], rings.mean(axis=1), x[-1]))


def _redistribute(reference, moved):
    """Spread centreline strain by translating intact rings along the path."""
    def arc(c):
        return np.r_[0., np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]

    centres = _centres(moved)
    before, after = arc(_centres(reference)), arc(centres)
    target = before[1:-1]*(after[-1]/before[-1])
    positions = np.column_stack([np.interp(target, after, coord) for coord in centres.T])
    moved[1:-1] += np.repeat(positions-centres[1:-1], 24, axis=0)


def separate_slips(slips, faces, sign, ribs, bind):
    """Resolve a superior-to-inferior stack in thorax-local millimetres.

    The oblique direction and load split are experimental. Do not infer
    contact forces from this position-based projection. Keep both caps
    fixed, smooth the motion of whole sections, then recover each volume.
    """
    result = slips.copy()
    outward = [sign, 0., 0.]
    # Determine the outer slip once in bind space, never from a moving
    # frame. Near the scapular tip the order can reverse as slips converge.
    lateral = [sign*_centres(x)[4:8, 0].mean() for x in bind]
    outside = np.diff(lateral) >= 0
    for step in range(12):
        if step == 9:
            # Equalizing section spacing may reintroduce small overlaps.
            # Recheck both neighbors and the rib wall in the final passes.
            for original, moved in zip(slips, result, strict=True):
                for x, y in zip(original, moved, strict=True):
                    _redistribute(x, y)
        for n, lower_outside in enumerate(outside):
            direction = np.array([sign*(.85 if lower_outside else -.85), -.53, 0.])
            share = (.28 if step < 3 else .08) if lower_outside else .75
            corrections = []
            for i, j, weight, normal in ((n+1, n, 1-share, direction),
                                         (n, n+1, share, -direction)):
                lower, axes = zip(*(_bounds(x, y[faces[j]], normal)
                                    for x, y in zip(result[i], result[j], strict=True)))
                if np.max(lower) < .01:
                    continue
                shift = weight*np.repeat(_smooth(np.minimum(lower, 10.)), 24, axis=1)
                corrections.append((i, shift[:, :, None]*np.asarray(axes)[:, None]))
            # Both corrections use the same pre-contact geometry.
            for i, delta in corrections:
                result[i, :, 1:-1] += delta
        for i, trajectory in enumerate(result):
            if np.array_equal(trajectory, slips[i]):
                continue
            lower, axes = zip(*(_bounds(x, ribs[i], outward) for x in trajectory))
            shift = np.repeat(_smooth(np.minimum(lower, 6.)), 24, axis=1)
            trajectory[:, 1:-1] += shift[:, :, None]*np.asarray(axes)[:, None]
    for i, trajectory in enumerate(result):
        for j, x in enumerate(trajectory):
            volume = abs(_volume6(slips[i, j], faces[i]))/6
            trajectory[j] = _restore(x, faces[i], 0, volume)
    return result


def replay(exe, motion, window, *, separate=False):
    """Generate a window of fitted slips in world metres with shared topology."""
    import subprocess
    from .full_body import bind, skeleton
    from .tissue_view import _decode_tissues, _frame_input

    cmd = [str(exe), '--costal-fit']
    joints, parts, _ = bind(subprocess.check_output(cmd+['--bind-bones'], text=True))
    frames, _ = skeleton(joints, motion['local_rad'][window], motion['root_m'][window],
                         motion['blades'][window])
    chest = frames['upper_chest']
    bones = {k: (owner, v, f) for k, owner, v, f, _ in parts}
    rows = subprocess.check_output(cmd+['--bind-fibres'], text=True).splitlines()
    volumes = {r.split()[0]: float(r.split()[-1]) for r in rows}
    identity = {k: np.eye(4)[None] for k in frames}
    obj = subprocess.check_output(cmd+['--tissue-frames'], text=True,
                                  input=_frame_input(identity, 0))
    rest = {k: (v*1000, f) for k, v, f, _ in _decode_tissues(obj, {}, volumes)}
    for side, sign in (('.L', 1), ('.R', -1)):
        owner, v, f = bones['scapula'+side]
        transforms = np.linalg.solve(chest, frames[owner])
        blades = [((v @ m[:3, :3].T + m[:3, 3])*1000)[f] for m in transforms]
        stack, walls, topology = [], [], []
        for number in range(1, 9):
            name = f'serratus_anterior_rib{number}{side}'
            x, faces = rest[name]
            neighbors = []
            for i in range(max(1, number-1), number+2):
                owner, v, f = bones[f'rib{i}{side}']
                if owner != 'upper_chest':
                    raise ValueError('Expected rigid thorax ribs')
                neighbors.append(v[f]*1000)
            poles = np.broadcast_to(x[[0, -1]], (len(chest), 2, 3)).copy()
            poles[:, 1] = transforms[:, :3, :3] @ x[-1] + transforms[:, :3, 3]*1000
            walls.append(np.concatenate(neighbors))
            topology.append((name, faces))
            stack.append(slide(x, faces, poles, walls[-1], sign, blades))
        if separate:
            stack = separate_slips(np.stack(stack), [f for _, f in topology], sign, walls,
                                   [rest[name][0] for name, _ in topology])
        for (name, faces), local in zip(topology, stack, strict=True):
            world = (local*.001) @ chest[:, :3, :3].transpose(0, 2, 1) + chest[:, None, :3, 3]
            yield name, world, faces


def main():
    import argparse
    from pathlib import Path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('clip', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--exe', type=Path, default=Path('build/core/avatelier_motion'))
    parser.add_argument('--start', type=int, default=0)
    parser.add_argument('--stop', type=int)
    parser.add_argument('--separate', action='store_true',
                        help='experimental contact between adjacent serratus slips')
    args = parser.parse_args()
    window = slice(args.start, args.stop)
    with np.load(args.clip) as motion:
        indices = np.arange(len(motion['root_m']))[window]
        if not len(indices) or args.output.resolve() == args.clip.resolve():
            parser.error('Expected a nonempty window and distinct output file')
        data = {'frames': indices}
        for name, vertices, faces in replay(args.exe, motion, window, separate=args.separate):
            data[name] = vertices
            data[name+'.faces'] = faces
    np.savez_compressed(args.output, **data)


if __name__ == '__main__':
    main()
