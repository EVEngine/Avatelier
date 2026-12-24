"""First angular harmonics for the native 24-vertex muscle sections.

The constant mode translates a ring. Two zero-mean modes can rotate the
section plane or redistribute width and depth without moving the centre.
All dimensional quantities within this module are in millimetres.
"""
import numpy as np

_ANGLE = np.arange(24)*(2*np.pi/24)
MODES = np.stack((np.cos(_ANGLE), np.sin(_ANGLE)), axis=1)


def section_weights(weights):
    """Expand per-vertex ring weights into translation, cosine and sine."""
    expanded = np.repeat(weights, 3, axis=1)
    interior = expanded[1:-1].reshape(-1, 24, weights.shape[1], 3)
    interior[:, :, :, 1:] *= MODES[None, :, None, :]
    return expanded


def area_vectors(offsets):
    """Oriented polygon areas, projected onto each ring's mean plane."""
    return .5*np.cross(offsets, np.roll(offsets, -1, axis=1)).sum(1)


def limit_modes(rings, coefficients):
    """Bound the change relative to the local radii, including thin collars."""
    axes = MODES.T@(rings-rings.mean(1, keepdims=True))/12.
    strain = np.linalg.norm(np.linalg.pinv(axes)@coefficients, ord=2, axis=(1, 2))
    # Trust region for the local linear model, not a tissue material constant.
    return coefficients*np.minimum(1., .4/np.maximum(strain, 1e-12))[:, None, None]


def deform_sections(rings, coefficients):
    """Apply limited modes and restore each projected area before volume fitting."""
    centre = rings.mean(1, keepdims=True)
    offsets = rings-centre
    moved = offsets+MODES@coefficients[:, 1:]
    original = area_vectors(offsets)
    current = area_vectors(moved)
    if np.any((original*current).sum(1) <= 0.):
        return None
    ratio = np.linalg.norm(original, axis=1)/np.linalg.norm(current, axis=1)
    return centre+coefficients[:, :1]+moved*np.sqrt(ratio)[:, None, None]


def section_metrics(before, after):
    """Measure the final area and tilt after the whole-muscle volume correction."""
    def sections(vertices):
        rings = vertices[1:-1].reshape(-1, 24, 3)
        vectors = area_vectors(rings-rings.mean(1, keepdims=True))
        area = np.linalg.norm(vectors, axis=1)
        if np.any(area <= 0.):
            raise ValueError('Degenerate section')
        return area, vectors/area[:, None]

    area, normal = sections(before)
    updated, direction = sections(after)
    ratio = updated/area
    cosine = (normal*direction).sum(1)
    return ratio.min(), ratio.max(), np.degrees(np.arccos(np.clip(cosine.min(), -1., 1.)))
