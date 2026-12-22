"""Bake DBCLS BodyParts3D Skull.stl into the offline bone layer. See docs/design/studies/skull.md."""
from pathlib import Path
import hashlib
import sys
import numpy as np
import trimesh as tr

source = Path(sys.argv[1])
if hashlib.sha256(source.read_bytes()).hexdigest() != 'ed6cfcc6c4f5ad820ae0e7dd667a26be61713f218bc37c35206b3fc5156d633f':
    raise ValueError('Expected the specific BodyParts3D Skull.stl identified in skull.md')
vertices, faces = np.unique(np.fromfile(source, '3f4,(3,3)f4,u2', offset=84)['f1'].reshape(-1, 3),
                            axis=0, return_inverse=True)
faces = faces.reshape(-1, 3)
# Connected components keyed by their first lexicographically sorted vertex.
parent = np.arange(len(vertices))
while np.ptp(parent[faces], axis=1).any():
    labels = parent[faces]
    np.minimum.at(parent, labels, labels.min(1)[:, None])
    parent = parent[parent]

groups = dict(skull=[1302, 20, 59693], frontal=[1001], sphenoid=[3136], ethmoid=[18886],
              vomer=[33706], mandible=[3928])
for name, right, left in [('parietal', 0, 30575), ('maxilla', 5553, 36174), ('zygomatic', 870, 75608),
                          ('nasal', 29635, 38922), ('palatine', 11784, 39169), ('lacrimal', 20678, 55529),
                          ('inferior_concha', 22342, 52836)]:
    groups[name+'.R'] = [right]
    groups[name+'.L'] = [left]
groups['upper_teeth'] = [10443,10553,11702,13880,16483,22044,29016,43788,54333,60217,62956,65252,65803,65829]
groups['lower_teeth'] = [9803,10937,14696,17307,21345,26057,31678,43769,51740,55919,60526,63337,64114,67648]

def bake(key):
    mesh = tr.Trimesh(vertices, faces[parent[faces[:, 0]] == key], process=False)
    mesh.remove_unreferenced_vertices()
    for ratio in [.16, .24, .4, .7, 1]:
        m = mesh.simplify_quadric_decimation(face_count=max(120, int(len(mesh.faces)*ratio))) if ratio < 1 else mesh.copy()
        # X lateral, Y up, Z anterior. Store hundredths of a template millimetre.
        m.vertices = np.rint((m.vertices[:, [0,2,1]] - [-.65,1421.65,-86]) * [91,89,-87])
        if m.is_volume and m.area_faces.min() > 2 and len(m.split(only_watertight=False)) == 1:
            return m
    raise ValueError(key)

from body_store import write_skull
records=[]
coords=[]
for name, ids in groups.items():
    mesh = tr.util.concatenate([bake(k) for k in ids])
    records.append((name, len(mesh.vertices), len(mesh.faces)))
    coords.extend(mesh.vertices.astype(int).reshape(-1))
    coords.extend(mesh.faces.astype(int).reshape(-1))
write_skull(records, coords)
print(len(records),sum(f for _,_,f in records))
