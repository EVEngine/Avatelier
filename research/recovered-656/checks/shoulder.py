"""Isolated functions from acromial_glide and serratus_glide."""
import numpy as np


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
