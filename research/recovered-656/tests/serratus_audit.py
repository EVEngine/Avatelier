"""Run PYTHONPATH=. python tests/serratus_audit.py to isolate serratus foldovers."""
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np

from tools.body.acromial_glide import glide
from tools.body.full_body import bind, skeleton
from tools.body.mesh_crossings import self_crossings
from tools.body.tissue_view import bind_volumes, snapshot


def main():
    exe = Path('build/core/avatelier_motion')
    j, parts, _ = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
    pose = np.zeros((1, 22, 3))
    for k, sign in enumerate((1, -1)):
        pose[0, 13+k, 2] = sign*(np.deg2rad(15.) - .45)
        pose[0, 16+k, 2] = sign*np.deg2rad(-75.) - pose[0, 13+k, 2]
    low, _ = skeleton(j, pose, np.zeros((1, 3)), np.zeros((1, 2)))
    shared, _ = glide(j, parts, low, share=True)
    rest = {key: np.eye(4)[None] for key in low}
    volumes = bind_volumes(exe)
    out = csv.writer(sys.stdout)
    out.writerow(['pose', 'slip', 'native_pairs', 'processed_pairs'])
    failed = False
    for label, frames in [('identity', rest), ('low', low), ('shared', shared)]:
        raw = {}
        seen = set()
        for key, v, f, _ in snapshot(exe, frames, 0, {}, volumes, native_meshes=raw):
            if not key.startswith('serratus_anterior_rib'):
                continue
            seen.add(key)
            a, b = raw[key]
            counts = self_crossings(a[b]), self_crossings(v[f])
            out.writerow([label, key, *counts])
            failed |= any(counts)
        if len(seen) != 16:
            raise RuntimeError('Expected eight serratus slips per side')
    return int(failed)


if __name__ == '__main__':
    sys.exit(main())
