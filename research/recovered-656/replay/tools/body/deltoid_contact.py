"""Experimental, position-based contact between adjacent deltoid heads.

Use on closed, non-self-intersecting replay lofts in metres. This computes
geometric displacements, not physical forces or time integration.
"""
import numpy as np

if __package__:
    from .tissue_view import _restore, _volume6
    from .mesh_crossings import self_crossings
else:
    from tissue_view import _restore, _volume6
    from mesh_crossings import self_crossings


def _dot(x, y):
    return (x*y).sum(axis=-1)


def _inside(points, triangles):
    """Winding number avoids ambiguous ray hits on shared edges."""
    low, high = triangles.min((0, 1)), triangles.max((0, 1))
    mask = ((points > low) & (points < high)).all(1)
    if mask.any():
        rays = triangles[None]-points[mask, None, None]
        rays /= np.maximum(np.linalg.norm(rays, axis=-1, keepdims=True), 1e-15)
        a, b, c = rays.transpose(2, 0, 1, 3)
        half_angle = np.arctan2(_dot(a, np.cross(b, c)),
                                1.+_dot(a, b)+_dot(b, c)+_dot(c, a))
        mask[mask] = abs(half_angle.sum(1)) > np.pi
    return mask


def _ring_offsets(vertices, triangles, *, reaction_faces=None):
    """Mean nearest exit vector per ring, including edge and corner projections."""
    points = vertices[1:-1]
    active = _inside(points, triangles)
    if not active.any():
        return np.zeros((10, 3))
    p = points[active, None]
    a, b, c = triangles.transpose(1, 0, 2)
    normal = np.cross(b-a, c-a)
    norm2 = _dot(normal, normal)
    plane = normal*(_dot(a-p, normal)/np.maximum(norm2, 1e-30))[:, :, None]
    projects = np.broadcast_to(norm2 > 1e-30, plane.shape[:2]).copy()
    candidates = [plane]
    for start, end in ((a, b), (b, c), (c, a)):
        edge = end-start
        projects &= _dot(p-start, np.cross(normal, edge)) >= 0.
        t = np.clip(_dot(p-start, edge)/np.maximum(_dot(edge, edge), 1e-24), 0., 1.)
        candidates.append(start+t[:, :, None]*edge-p)
    plane[~projects] = np.inf
    vectors = np.concatenate(candidates, axis=1)
    nearest = _dot(vectors, vectors).argmin(1)
    exits = vectors[np.arange(len(p)), nearest]
    if reaction_faces is not None:
        # The smaller neighbour can be embedded without containing a
        # single deltoid vertex. Distribute the opposite displacement
        # over the contacted triangle's rings. Poles have zero mobility.
        ids = reaction_faces[nearest % len(triangles)].ravel()
        free = (ids > 0) & (ids < 241)
        rings = (ids[free]-1)//24
        force = np.zeros((10, 3))
        np.add.at(force, rings, -np.repeat(exits, 3, axis=0)[free])
        # At least one ring of support avoids amplifying isolated samples.
        return force/np.maximum(24, np.bincount(rings, minlength=10))[:, None]
    shift = np.zeros_like(points)
    shift[active] = exits
    count = active.reshape(10, 24).sum(1)
    return shift.reshape(10, 24, 3).sum(1)/np.maximum(1, count)[:, None]


def coupled_deltoids(meshes, iterations=5):
    """Return a new mapping with only the six deltoid vertex buffers copied.

    Each Jacobi step evaluates both directions before moving any ring. Fit
    translations with a squared second-difference penalty and zero pole
    displacement. Restore each head's incoming volume after each step.
    """
    result = meshes.copy()
    curvature = np.diff(np.eye(12), n=2, axis=0)[:, 1:-1]
    system = np.eye(10)+curvature.T@curvature
    for side in ('.L', '.R'):
        names = ['deltoid_'+part+side for part in ('anterior', 'lateral', 'posterior')]
        for name in names:
            v, f = meshes[name]
            if v.shape != (242, 3) or self_crossings(v[f]):
                raise ValueError(f'Expected a simple ten-ring deltoid loft for {name}')
            result[name] = (v.copy(), f)
        heads = [result[name] for name in names]
        volumes = [abs(_volume6(v, f))/6 for v, f in heads]
        for _ in range(iterations):
            a, b, c = [v[f] for v, f in heads]
            x, y, z = [v for v, _ in heads]
            offsets = [_ring_offsets(x, b), _ring_offsets(y, a)+_ring_offsets(y, c),
                       _ring_offsets(z, b)]
            if np.max(np.abs(offsets)) < 1e-9:
                break
            for (v, f), offset, volume in zip(heads, offsets, volumes):
                rings = v[1:-1].reshape(10, 24, 3)
                rings += np.linalg.solve(system, offset)[:, None]
                v[:] = _restore(v, f, 0, volume)
    return result


def _rings(v):
    return v[1:-1].reshape(10, 24, 3)


def _path(v):
    # Centreline relative to the moving chord, so root translations and
    # changes of the attachment span do not enter the temporal penalty.
    t = np.arange(1, 11)[:, None]/11
    return _rings(v).mean(1)-(1-t)*v[0]-t*v[-1]


def _contact_step(meshes, names, side):
    x, y, z = [meshes[key][0] for key in names]
    a, b, c = [v[f] for v, f in (meshes[key] for key in names)]
    posterior = _ring_offsets(z, b)
    for neighbour in ('infraspinatus', 'teres_minor', 'triceps_long', 'triceps_lateral'):
        v, f = meshes[neighbour+side]
        forward = _ring_offsets(z, v[f])
        reverse = _ring_offsets(v, c, reaction_faces=meshes[names[2]][1])
        posterior += .5*(forward+reverse)
    return np.array([_ring_offsets(x, b), _ring_offsets(y, a)+_ring_offsets(y, c), posterior])


def contact_window(frames, iterations=8):
    """Offline contact on a short, contiguous, uniformly sampled replay window.

    The temporal term penalizes second differences in sample space and
    uses future frames. Four cuff/triceps surfaces are fixed obstacles.
    Input and output share all buffers except the deltoid vertices.
    """
    n = len(frames)
    if n < 3:
        raise ValueError('Need at least three consecutive samples')
    result = [m.copy() for m in frames]
    curvature = np.diff(np.eye(12), n=2, axis=0)[:, 1:-1]
    spatial = np.eye(10)+curvature.T@curvature
    difference = np.diff(np.eye(n), n=2, axis=0)
    temporal = np.eye(n)+difference.T@difference
    for side in ('.L', '.R'):
        names = ['deltoid_'+part+side for part in ('anterior', 'lateral', 'posterior')]
        for m in result:
            for key in names:
                v, f = m[key]
                if v.shape != (242, 3) or self_crossings(v[f]):
                    raise ValueError(f'Expected a simple ten-ring deltoid loft for {key}')
                m[key] = v.copy(), f
        path = np.array([[_path(m[k][0]) for k in names] for m in frames])
        volumes = [[abs(_volume6(*m[k]))/6 for k in names] for m in frames]
        delta = np.zeros_like(path)
        for _ in range(iterations):
            forces = np.array([_contact_step(m, names, side) for m in result])
            proposal = delta+np.linalg.solve(spatial, forces)
            active = np.any(proposal, axis=(0, 2, 3))
            if not active.any():
                break
            # Solve the least-squares fit to the contact proposal with a
            # squared acceleration penalty. End samples have no ghost frames.
            fitted = np.linalg.solve(temporal, (proposal+path).reshape(n, -1))
            delta[:, active] = (fitted.reshape(path.shape)-path)[:, active]
            for i, m in enumerate(result):
                for j in np.flatnonzero(active):
                    key = names[j]
                    v, f = m[key]
                    v[:] = frames[i][key][0]
                    _rings(v)[:] += delta[i, j, :, None]
                    v[:] = _restore(v, f, 0, volumes[i][j])
    return result
