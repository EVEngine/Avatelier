"""Offline shoulder contact with moving lofts and rigid display bones.

Positions in replay meshes are in metres. Boolean operations, gradients and
translations use millimetres. Requires manifold3d 4.0.0. A sample window is
solved together, so this is unsuitable for causal playback.
"""
from itertools import combinations

import numpy as np
from manifold3d import Error, Manifold, Mesh64

if __package__:
    from .section_modes import deform_sections, limit_modes, section_weights, section_metrics
    from .mesh_crossings import self_crossings
    from .tissue_view import _restore, _volume6
else:
    from section_modes import deform_sections, limit_modes, section_weights, section_metrics
    from mesh_crossings import self_crossings
    from tissue_view import _restore, _volume6


MOVING = ('deltoid_anterior', 'deltoid_lateral', 'deltoid_posterior',
          'infraspinatus', 'teres_minor', 'triceps_long', 'triceps_lateral')
BOUNDARY = ('biceps_long', 'biceps_short', 'teres_major', 'triceps_medial',
            'coracobrachialis', 'trapezius_lower', 'trapezius_middle',
            'pectoralis_clavicular', 'pectoralis_sternal', 'pectoralis_costal',
            'latissimus_iliac', 'latissimus_costal', 'latissimus_thoracic')
BONES = ('scapula', 'clavicle', 'humerus')


def _solid(v, f, width=0, *, flexible=False):
    points = v*1000.
    if width:
        # One scalar per free section. The Boolean interpolates these on
        # clipped triangles, preserving the shape functions of each loft.
        count, remainder = divmod(len(v)-2, 24)
        if remainder or not 0 < count <= width:
            raise ValueError('Expected a 24-point loft with two fixed poles')
        weights = np.zeros((len(v), width))
        weights[1:-1, :count] = np.repeat(np.eye(count), 24, axis=0)
        if flexible:
            weights = section_weights(weights)
        points = np.hstack((points, weights))
    if _volume6(v, f) < 0:
        f = f[:, ::-1]
    obj = Manifold(Mesh64(np.ascontiguousarray(points, dtype=np.float64),
                          np.ascontiguousarray(f, dtype=np.uint64))).as_original()
    if obj.status() != Error.NoError or obj.is_empty():
        raise ValueError(f'Invalid contact solid: {obj.status()}')
    return obj


def _overlap(a, b):
    common = a ^ b
    volume = common.volume()
    if common.status() != Error.NoError or not np.isfinite(volume) or volume < -1e-4:
        raise ValueError('Invalid shoulder intersection')
    return common, max(0., volume)


def _gradient(common, owners, width):
    """Derivative of intersection volume with respect to the supplied modes.

    Integrate the outward area vector over each moving piece of the cut
    surface, weighted by the linear basis at the triangle centroid. The
    run offsets count indices, not triangles. Bone pieces have no DOFs.
    """
    mesh = common.to_mesh64()
    gradient = np.zeros((len(owners), width, 3))
    for k, key in enumerate(mesh.run_original_id):
        if key not in owners:
            continue
        first, end = mesh.run_index[k:k+2]//3
        points = mesh.vert_properties[mesh.tri_verts[first:end]]
        a, b, c = points[:, :, :3].transpose(1, 0, 2)
        area = .5*np.cross(b-a, c-a)
        gradient[owners[key]] += points[:, :, 3:].mean(1).T@area
    return gradient


def _step(heads, obstacles, width):
    bodies = [_solid(v, f, width) for v, f in heads]+obstacles
    owners = {body.original_id(): i for i, body in enumerate(bodies[:len(heads)])}
    rows, targets = [], []
    for i, j in combinations(range(len(bodies)), 2):
        if i >= len(heads):
            break
        common, volume = _overlap(bodies[i], bodies[j])
        if volume < .001:
            continue
        gradient = _gradient(common, owners, width*modes)
        norm = np.linalg.norm(gradient)
        if norm > 1.e-9:
            rows.append(gradient.ravel()/norm)
            targets.append(min(4., volume/norm))
    shape = (len(heads), width, 3*modes)
    if not rows:
        return np.zeros(shape)
    # Damped least squares in contact space. The 4 mm linearized target
    # cap limits steps at near-containment where the gradient vanishes.
    jac = np.stack(rows)
    multipliers = np.linalg.solve(jac@jac.T+.25*np.eye(len(rows)), targets)
    return -(jac.T@multipliers).reshape(shape)


def _candidate(base, displacement, volume):
    vertices, faces = base
    moved = vertices.copy()
    rings = moved[1:-1].reshape(-1, 24, 3)
    if displacement.shape[1] == 9:
        updated = deform_sections(rings*1000., displacement[:len(rings)].reshape(-1, 3, 3))
        if updated is None:
            return None
        rings[:] = updated*.001
    else:
        rings += displacement[:len(rings), None]*.001
    moved = _restore(moved, faces, 0, volume)
    if not np.isfinite(moved).all() or self_crossings(moved[faces]):
        return None
    if abs(_volume6(moved, faces)-_volume6(vertices, faces)) > 6*volume*1e-5:
        return None
    return moved, faces


def _solve(rows, beds, iterations):
    """Fit section translations over a short, uniformly sampled window."""
    n = len(rows)
    width = max((len(v)-2)//24 for v, _ in rows[0])
    count = len(rows[0])
    spatial = np.zeros((count, width, width))
    for j, (vertices, _) in enumerate(rows[0]):
        size = (len(vertices)-2)//24
        curvature = np.diff(np.eye(size+2), n=2, axis=0)[:, 1:-1]
        spatial[j, :size, :size] = np.linalg.inv(np.eye(size)+curvature.T@curvature)
    difference = np.diff(np.eye(n), n=2, axis=0)
    temporal = np.eye(n)+difference.T@difference
    volumes = [[abs(_volume6(*entry))/6 for entry in row] for row in rows]
    delta = np.zeros((n, count, width, 9 if flexible else 3))
    result = [list(row) for row in rows]
    for _ in range(iterations):
        pressure = np.array([_step(row, bed, width) for row, bed in zip(result, beds)])
        proposed = np.linalg.solve(temporal, (delta+spatial@pressure).reshape(n, -1))
        proposed = proposed.reshape(delta.shape)
        if elastic or flexible:
            for i, row in enumerate(rows):
                for j, (vertices, _) in enumerate(row):
                    size = (len(vertices)-2)//24
                    local = proposed[i, j, :size]
                    if elastic:
                        local[:, :3] = _relax_spans(vertices, local[:, :3])
                    if flexible:
                        rings = vertices[1:-1].reshape(size, 24, 3)*1000.
                        local[:, 3:] = limit_modes(rings, local[:, 3:].reshape(size, 2, 3)).reshape(size, 6)
        for j in range(count):
            change = proposed[:, j]-delta[:, j]
            if not np.any(change):
                continue
            # Use the same fraction throughout the window. If no step is
            # feasible, retain the last valid shapes for this entire muscle.
            for scale in (1., .5, .25, .125, .0625):
                trial = delta[:, j]+scale*change
                updates = []
                for i, row in enumerate(rows):
                    mesh = _candidate(row[j], trial[i], volumes[i][j])
                    if mesh is None:
                        break
                    updates.append(mesh)
                if len(updates) == n:
                    delta[:, j] = trial
                    for row, mesh in zip(result, updates):
                        row[j] = mesh
                    break
    return result


def _obstacles(side, parts, transforms, indices):
    bones = {key: (owner, _solid(v, f)) for key, owner, v, f, _ in parts
             if key.endswith(side) and key[:-2] in BONES}
    for i in indices:
        yield {name: bone.transform(transforms[owner][i, :3, :4]*[1., 1., 1., 1000.])
               for name, (owner, bone) in bones.items()}


def joint_window(samples, parts, transforms, indices, iterations=16):
    """Solve both shoulders and return copies plus rigid bone beds and exclusions.

    All seven muscle lofts move. Other closed tissues and the display bones
    at each supplied pose are fixed boundaries. Omit self-crossing boundary
    meshes explicitly rather than trusting their Boolean volumes.
    A reference adds transverse tension from bind lofts. Elastic mode
    penalizes chord stretch. Optional polishing starts a fresh contact
    solve from the adjusted geometry, resetting the chord reference.
    """
    if len(samples) < 3 or len(indices) != len(samples) or np.any(np.diff(indices) != 1):
        raise ValueError('Expected a contiguous window of at least three samples')
    result = [m.copy() for m in samples]
    posed = [{} for _ in samples]
    skipped = [[] for _ in samples]
    for side in ('.L', '.R'):
        keys = [name+side for name in MOVING]
        beds = []
        rows = []
        for i, bones in enumerate(_obstacles(side, parts, transforms, indices)):
            if len(bones) != len(BONES):
                raise ValueError(f'Incomplete shoulder bone bed for {side}')
            posed[i].update(bones)
            bed = list(bones.values())
            m = samples[i]
            for key in keys:
                v, f = m[key]
                if v.shape != samples[0][key][0].shape or self_crossings(v[f]):
                    raise ValueError(f'Invalid moving loft {key} at frame {indices[i]}')
            rows.append([m[key] for key in keys])
            for name in BOUNDARY:
                key = name+side
                v, f = m[key]
                if self_crossings(v[f]):
                    skipped[i].append(key)
                else:
                    bed.append(_solid(v, f))
            beds.append(bed)
        for m, row in zip(result, _solve(rows, beds, iterations)):
            m.update(zip(keys, row))
    return result, posed, skipped


def bone_metrics(meshes, side, bones):
    """Report pairwise mm³. Leave invalid source surfaces unmeasured."""
    result = {}
    for name in MOVING:
        v, f = meshes[name+side]
        body = None if self_crossings(v[f]) else _solid(v, f)
        for bone in BONES:
            result[f'{name}_{bone}_mm3'] = (None if body is None else
                                            _overlap(body, bones[bone+side])[1])
    return result
