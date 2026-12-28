"""Compare the plane constraint to triangle distances (python-fcl 0.7.0.11)."""
import numpy as np


def surface(meshes):
    import fcl
    model = fcl.BVHModel()
    model.beginModel(sum(len(f) for v, f in meshes), sum(len(v) for v, f in meshes))
    for v, f in meshes:
        model.addSubModel(np.ascontiguousarray(v, dtype=float),
                          np.ascontiguousarray(f, dtype=np.int32))
    model.endModel()
    return fcl.CollisionObject(model)


def clearance(blade, chest, rotation, offset):
    """Surface gap in mm. Zero denotes touching or intersecting triangles."""
    import fcl
    blade.setTransform(fcl.Transform(rotation.as_matrix(), offset))
    if fcl.collide(blade, chest, fcl.CollisionRequest(), fcl.CollisionResult()):
        return 0.
    gap = fcl.distance(blade, chest, fcl.DistanceRequest(), fcl.DistanceResult())
    if not np.isfinite(gap) or gap < 0:
        raise ValueError('Invalid surface distance')
    return gap*1000


def refine(blade, chest, sc, ac, target, path, safe, centres, gap_mm=1., *, guard=True):
    """Reduce the plane correction along a rigid arc and regularize across poses.

    The blade mesh is AC-local. Chest vertices and AC positions are in metres.
    Only sampled poses are certified. Do not assume distance is monotone along
    the arc, or apply this to sweeps with additional wrist constraints.
    """
    from scipy.optimize import minimize
    from scipy.spatial.transform import Rotation

    length = np.linalg.norm(ac-sc)
    shaft = path-sc
    shaft *= length / np.linalg.norm(shaft, axis=1)[:, None]
    direction = (centres-sc)/length
    unit = shaft/length
    swing = Rotation.from_quat(np.column_stack((
        np.cross(unit, direction), 1+np.sum(unit*direction, axis=1)))).as_rotvec()
    turn = (safe*target.inv()).as_rotvec()

    def evaluate(i, weight):
        rotation = Rotation.from_rotvec(weight*turn[i])*target[i]
        centre = sc+Rotation.from_rotvec(weight*swing[i]).apply(shaft[i])
        return clearance(blade, chest, rotation, centre)

    lower = np.zeros(len(path))
    for i in range(len(path)):
        if evaluate(i, 0.) >= gap_mm:
            continue
        lo, hi = 0., 1.
        for _ in range(8):
            mid = (lo+hi)*.5
            if evaluate(i, mid) >= gap_mm:
                hi = mid
            else:
                lo = mid
        lower[i] = hi

    # Scale entire corrections, smoothing their vectors rather than the
    # weights (a unit weight can also mean almost no correction).
    correction = np.column_stack((swing, turn))
    second = np.diff(np.eye(len(path)), n=2, axis=0)
    q = 40*(second.T @ second)*(correction @ correction.T)
    q += np.diag(9*np.sum(swing*swing, axis=1)+np.sum(turn*turn, axis=1))
    result = minimize(lambda w: (.5*w@q@w, q@w), lower, jac=True,
                      bounds=list(zip(lower, np.ones(len(lower)))),
                      method='SLSQP', options={'ftol': 1e-10, 'maxiter': 300})
    if not result.success:
        raise RuntimeError(result.message)
    weights = result.x.copy()
    for i, w in enumerate(weights):
        if evaluate(i, w) < gap_mm-1e-5:
            weights[i] = lower[i]
    # A failed interval affects both endpoints. Blend nearby corrections
    # back towards the feasible plane solution, checking neighbours again.
    for _ in range(12):
        rot = Rotation.from_rotvec(weights[:, None]*turn)*target
        pos = sc+Rotation.from_rotvec(weights[:, None]*swing).apply(shaft)
        gaps = np.array([clearance(blade, chest, r, t) for r, t in zip(rot, pos)])
        failing = gaps < gap_mm-1e-5
        if guard:
            mid = interval_gaps(blade, chest, sc, ac, rot, pos)[:, 0]
            bad = mid < gap_mm+.025
            bad &= (weights[:-1] < 1) | (weights[1:] < 1)
            bad |= mid < gap_mm-1e-5
            failing[:-1] |= bad
            failing[1:] |= bad
        if not failing.any():
            return rot, pos, gaps
        amount = np.convolve(failing.astype(float), [.025, .1, .025], mode='same')
        weights = np.minimum(1., weights+amount)
    raise ValueError('Could not maintain clearance between poses')


def interval_gaps(blade, chest, sc, ac, rot, pos, subdivisions=2):
    """Sample interior gaps with spherical rotation and fixed shaft length."""
    from scipy.spatial.transform import Slerp
    t = np.arange(1, subdivisions)/subdivisions
    query = np.arange(len(pos)-1)[:, None]+t
    shaft = pos[:-1, None, :]-sc + t[None, :, None]*np.diff(pos, axis=0)[:, None, :]
    shaft *= np.linalg.norm(ac-sc)/np.linalg.norm(shaft, axis=2, keepdims=True)
    rotations = Slerp(np.arange(len(pos)), rot)(query.ravel())
    return np.array([clearance(blade, chest, r, c)
                     for r, c in zip(rotations, sc+shaft.reshape(-1, 3))]).reshape(query.shape)
