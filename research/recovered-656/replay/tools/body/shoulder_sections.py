"""Compare native bind sections at equal heights. Offline dependencies include
Shapely 2 and matplotlib. Section areas are local, not penetration volumes.
Run python -m tools.body.shoulder_sections BASE.obj TRIAL.obj > sections.csv
with OBJ files from avatelier_motion --bind-anatomy.
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np
import shapely

from .bind_shoulder import meshes


def section(vertices, faces, height):
    """Slice in mm. Compute each edge once so both incident faces share endpoints."""
    edges, index = np.unique(np.sort(faces[:, [[0, 1], [1, 2], [2, 0]]], axis=2).reshape(-1, 2),
                             axis=0, return_inverse=True)
    a, b = (vertices[edges]*1000).transpose(1, 0, 2)
    cut = (a[:, 1] > height) != (b[:, 1] > height)
    points = np.zeros_like(a)
    delta = b[cut]-a[cut]
    points[cut] = a[cut]+delta*((height-a[cut, 1])/delta[:, 1])[:, None]
    lines = points[index.ravel()[cut[index.ravel()]]].reshape(-1, 2, 3)[:, :, [0, 2]]
    if not len(lines):
        return shapely.Polygon()
    return shapely.build_area(shapely.node(shapely.multilinestrings(lines)))


def compare(paths, side, output, dense=False):
    import matplotlib.pyplot as plt
    from shapely.plotting import plot_polygon

    names = ['deltoid_anterior', 'deltoid_lateral', 'deltoid_posterior',
             'humerus', 'humeral_head', 'coracoid', 'acromion', 'clavicle', 'scapula']
    colors = ['#e65539', '#008c92', '#5753ab']+['#ab9570']*6
    heights = [1385, 1355, 1325, 1295, 1265]
    fig, axes = plt.subplots(len(paths), len(heights), squeeze=False,
                             figsize=(14, 3.5*len(paths)), layout='constrained')
    writer = csv.writer(sys.stdout)
    writer.writerow(['model', 'side', 'height_mm', 'pair', 'gap_mm', 'overlap_mm2'])
    for row, path in enumerate(paths):
        parts = dict(meshes(path.read_text()))
        def measure(height):
            a, b, c = [section(*parts[name+side], height) for name in names[:3]]
            for i, (first, second) in enumerate(((a, b), (b, c))):
                writer.writerow([path.stem, side, height, names[i]+'/'+names[i+1],
                                 first.distance(second), first.intersection(second).area])

        # Midpoint quadrature on the default body. Retain the same five
        # camera planes for visual checks regardless of CSV resolution.
        for height in np.arange(1250.5, 1390., 1.) if dense else heights:
            measure(height)
        for ax, height in zip(axes[row], heights):
            shapes = [section(*parts[name+side], height) for name in names]
            for shape, color in zip(shapes, colors):
                if not shape.is_empty:
                    plot_polygon(shape, ax=ax, color=color, add_points=False, alpha=.65)
            ax.set_aspect('equal')
            ax.set_xlim((-310, -130) if side == '.R' else (130, 310))
            ax.set_ylim(-95, 95)
            ax.set_title(f'{path.stem} / {height} mm')
    fig.suptitle('Anterior (red)   |   Lateral (teal)   |   Posterior (purple)   |   Bone (tan)')
    fig.savefig(output, dpi=140)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('paths', nargs='+', type=Path)
    parser.add_argument('--side', choices=['.R', '.L'], default='.R')
    parser.add_argument('--output', default='sections.png')
    parser.add_argument('--dense', action='store_true',
                        help='sample CSV every mm from y=1250.5 to 1389.5 on the default body')
    args = parser.parse_args()
    compare(args.paths, args.side, args.output, args.dense)
