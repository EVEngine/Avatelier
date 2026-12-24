"""Audit both anterior deltoids against native contact bones before motion.

Run python -m tools.body.bind_shoulder from the project root. Depth and area
are face-centre estimates. The attachment exclusion applies only to crossings.
"""
import argparse
import csv
import subprocess
import sys

import numpy as np

from .mesh_crossings import crossing_count, max_turn_degrees, sampled_overlap, self_crossings


def meshes(obj):
    offset = 1
    for block in obj.split('\no ')[1:]:
        name, body = block.split('\n', 1)
        vertices, faces = body.split('\nf ', 1)
        v = np.fromstring(vertices[2:].replace('\nv ', ' '), sep=' ').reshape(-1, 3)
        f = np.fromstring(faces.replace('\nf ', ' '), dtype=np.int32, sep=' ').reshape(-1, 3) - offset
        if f.min() < 0 or f.max() >= len(v):
            raise ValueError(name)
        yield name, (v, f)
        offset += len(v)


def audit(exe):
    parts = dict(meshes(subprocess.check_output([exe, '--bind-anatomy'], text=True)))
    for side in ('.R', '.L'):
        v, f = parts['deltoid_anterior'+side]
        surface = v[f]
        pairs = self_crossings(surface)
        turn = max_turn_degrees(v)
        for bone in ('clavicle', 'scapula', 'acromion', 'coracoid', 'humerus', 'humeral_head'):
            points, faces = parts[bone+side]
            solid = points[faces]
            pole = v[0] if bone == 'clavicle' else v[-1] if bone == 'humerus' else None
            hits = crossing_count(surface, solid, pole)
            yield side, pairs, turn, bone, hits, *sampled_overlap(surface, solid)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--exe', default='build/core/avatelier_motion')
    writer = csv.writer(sys.stdout)
    writer.writerow(('side', 'self_pairs', 'turn_deg', 'bone', 'crossings', 'depth_mm', 'area_mm2'))
    writer.writerows(audit(parser.parse_args().exe))
