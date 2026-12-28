"""Offline coupled SC swing and scapular rotation in a rigid chest frame."""
import numpy as np
from scipy.optimize import minimize
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


def coupled(sc, ac, target, centres, blade, ribs, gap=.001, *, reach=None):
    """Keep SC fixed, AC shared and clavicle length exact throughout the sweep.

    Select a posterior supporting plane per sample, then optimize the whole
    sweep. Optional reach=(gh, wrist_positions, radius) preserves the shoulder
    to wrist distance after the fixed first pose. A plane separating both convex hulls also separates their surfaces.
    """
    length = np.linalg.norm(ac-sc)
    arm = centres-sc
    arm *= length / np.linalg.norm(arm, axis=1)[:, None]
    points = blade[ConvexHull(blade).vertices] - ac
    planes = ConvexHull(ribs).equations
    planes = planes[planes[:, 2] < -.45]
    normals = planes[:, :3]
    chosen = []
    for direction, rot in zip(arm, target):
        offsets = rot.apply(points)
        proj = offsets @ normals.T
        worst = proj.argmin(0)
        deficit = gap - (proj.min(0) + normals @ (sc+direction) + planes[:, 3])
        lever = np.linalg.norm(np.cross(direction, normals), axis=1)**2
        lever += np.linalg.norm(np.cross(offsets[worst], normals), axis=1)**2
        chosen.append(planes[np.argmin(deficit / np.sqrt(lever+1e-12))])
    selected = np.array(chosen)
    n = selected[:, :3]
    indices = np.arange(len(n))

    def state(x):
        swing, turn = x.reshape(-1, 6).T.reshape(2, 3, -1).transpose(0, 2, 1)
        shaft = Rotation.from_rotvec(swing).apply(arm)
        rot = Rotation.from_rotvec(turn) * target
        local = rot.inv().apply(n)
        proj = local @ points.T
        tip = rot.apply(points[proj.argmin(1)])
        dist = proj.min(1) + np.sum((sc+shaft)*n, axis=1) + selected[:, 3]
        return shaft, rot, tip, dist

    def cost(x):
        u = x.reshape(-1, 6)
        bend = np.diff(u, n=2, axis=0)
        g = u.copy()
        g[:-2] += 40*bend
        g[1:-1] -= 80*bend
        g[2:] += 40*bend
        return .5*(x@x+40*np.sum(bend*bend)), g.ravel()

    def derivative(x, shaft, tip, direction):
        # Left Jacobian of exp maps rotation-vector increments to spatial turns.
        w = x.reshape(-1, 3)
        a = np.linalg.norm(w, axis=1, keepdims=True)
        grad = np.column_stack((np.cross(shaft, direction), np.cross(tip, direction))).reshape(-1, 3)
        cross = np.cross(w, grad)
        second = (1-np.sinc(a/np.pi))/np.maximum(a*a, 1e-15)
        grad = grad - .5*np.sinc(a/(2*np.pi))**2*cross + second*np.cross(w, cross)
        out = np.zeros((len(n), len(n), 6))
        out[indices, indices] = grad.reshape(-1, 6)
        return out.reshape(len(n), -1)

    def jac(x):
        shaft, _, tip, _ = state(x)
        return derivative(x, shaft, tip, n)

    constraints = [dict(type='ineq', fun=lambda x: state(x)[3]-gap, jac=jac)]
    if reach is not None:
        gh, wrists, radius = reach

        def radial(x, gradient=False):
            shaft, rot, _, _ = state(x)
            offset = rot.apply(gh-ac)
            delta = sc+shaft+offset-wrists
            distance = np.linalg.norm(delta, axis=1)
            if gradient:
                return derivative(x, shaft, offset, delta/distance[:, None])[1:]
            return (distance-radius)[1:]

        constraints.append(dict(type='eq', fun=radial, jac=lambda x: radial(x, True)))

    result = minimize(cost, np.zeros(6*len(n)), jac=True, method='SLSQP',
                      bounds=[(0, 0)]*6 + [(None, None)]*(6*len(n)-6),
                      constraints=constraints, options={'ftol': 1e-10, 'maxiter': 300})
    shaft, rot, _, dist = state(result.x)
    if not result.success or dist.min() < gap-1e-8:
        raise RuntimeError(result.message)
    return rot, sc+shaft, dist


def transport_arm(frames, side, gh, rotation, translation):
    """Return replacement world frames for the blade and its arm subtree.

    Preserve absolute arm orientation and existing forearm twist. The caller
    supplies the solved blade transform and handles clavicle swing separately.
    """
    from .full_body import HANDS
    key = 'scapula.' + side
    blade = frames[key].copy()
    blade[:, :3, :3] = rotation.as_matrix()
    blade[:, :3, 3] = translation

    def pivot(m):
        return m[:, :3, :3] @ gh + m[:, :3, 3]

    delta = pivot(blade) - pivot(frames['shoulder.' + side])
    result = {key: blade}
    names = [part + '.' + side for part in
             ('shoulder', 'elbow', 'wrist', 'hand', 'ulna', 'radius', 'biceps_join')]
    for name in names + [k for k in HANDS if k.endswith('.' + side)]:
        if name in frames:
            result[name] = frames[name].copy()
            result[name][:, :3, 3] += delta
    return result
