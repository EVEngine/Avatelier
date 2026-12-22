"""Generate the pelvic and shin meshes from BodyParts3D STL files. See docs/design/studies/leg-bones.md."""
from pathlib import Path
import hashlib
import sys
import numpy as np

digests = {
    'Pelvis': '0275e9e2418a5045bc32de8f38aabdadbbcff397d4fb65f56631d57140e546ef',
    'Tibia': '690375005e8e8fcb356b5456f1d747999bce2e99d8c3d89970b60e9cfef4c704',
    'Fibula': '6ed4970496b12f890f3fd43206d46c1cbc251e679195bbea11db5b86caeb7a43',
}

def parts(k):
    source = Path(sys.argv[1]) / (k + '.stl')
    if hashlib.sha256(source.read_bytes()).hexdigest() != digests[k]:
        raise ValueError('Unexpected input: ' + str(source))
    tri = np.fromfile(source, '3f4,(3,3)f4,u2', offset=84)['f1']
    v, f = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
    f = f.reshape(-1, 3)
    p = np.arange(len(v))
    while np.ptp(p[f], axis=1).any():
        labels = p[f]
        np.minimum.at(p, labels, labels.min(1)[:, None])
        p = p[p]
    for i in np.unique(p):
        a = v[p == i].astype(float)
        if a[:, 0].mean() < -10:
            continue
        name = 'sacral' if abs(a[:, 0].mean()) < 10 else k.lower()
        idx = np.cumsum(p == i) - 1
        yield name, a, idx[f[p[f[:, 0]] == i]]

from body_store import write_leg
meshes = []
for key in digests:
    for name, v, f in parts(key):
        # Same axes and 0.91 scale as the femur. Centre the pelvic data at
        # the midline, the paired shin meshes at the tibial plateau.
        origin = [0, 811.11, -78.99] if key == "Pelvis" else [71.06, 370, -80.79]
        q = np.rint((v[:, [0, 2, 1]] - origin) * [91, 91, -91]).astype(int)
        a, b, c = q[f].transpose(1, 0, 2)
        assert (a * np.cross(b, c)).sum() > 0
        meshes.append((name, q, f))
write_leg(meshes)
