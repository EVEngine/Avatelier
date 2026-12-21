"""Bake the BodyParts3D femur and fixed material attachments. See docs/design/studies/femur.md."""
import hashlib
from pathlib import Path
import sys
import numpy as np

source = Path(sys.argv[1])
if hashlib.sha256(source.read_bytes()).hexdigest() != 'c5cb59f52b5ab2bb4ad4266b7457729d23f10b144bf0c1719d5cb7803c506bb9':
    raise ValueError("Expected BodyParts3D_Femur.stl")
tri = np.fromfile(source, '3f4,(3,3)f4,u2', offset=84)['f1']
v, f = np.unique(tri[tri[:, :, 0].min(1) > 0].reshape(-1, 3), axis=0, return_inverse=True)
f = f.reshape(-1, 3)
# Local coordinates relative to the sphere fit at the hip. Rotate STL to Y up.
v = np.rint((v[:, [0, 2, 1]].astype(float) - [86.16, 811.11, -78.99]) * [91, 91, -91]).astype(int)
a,b,c = v[f].transpose(1,0,2)
assert (a * np.cross(b,c)).sum() > 0
# Template landmarks in millimetres. Project once, never reselect a triangle during fitting.
hints = dict(gluteus=(43,-91,-28), gluteus_medius=(58,-20,-15),
             gluteus_minimus=(53,-23,1), piriformis=(48,-6,-17),
             obturator_internus=(38,-22,-20), quadratus_femoris=(35,-48,-25),
             psoas_major=(17,-52,-15), iliacus=(18,-55,-9),
             vastus_intermedius=(30,-82,12), vastus_lateralis=(51,-49,-3),
             vastus_medialis=(18,-104,-7), biceps_femoris_short=(21,-201,-7),
             adductors=(-23,-357,-10), adductor_longus=(0,-236,-6),
             adductor_brevis=(10,-135,-8), gastrocnemius=(-25,-381,-23),
             gastrocnemius_lateral=(10,-385,-24))
t = np.clip((-v[:,1]*.01-92)/235,0,1)
points = v*.01 + (t*t*(3-2*t))[:,None]*[7.1,-12.33,4.2]
def project(hint):
    a,b,c = points[f].transpose(1,0,2)
    basis = np.stack((b-a,c-a),axis=2)
    uv = (np.linalg.pinv(basis) @ (hint-a)[:,:,None])[:,:,0]
    w = np.column_stack((1-uv.sum(1),uv))
    candidates = [w]
    for i in range(3):
        start,end = points[f[:,i]],points[f[:,(i+1)%3]]
        d = end-start
        x = np.clip(((hint-start)*d).sum(1)/(d*d).sum(1),0,1)
        candidates.append(np.roll(np.column_stack((1-x,x,0*x)),i,axis=1))
    weights = np.stack(candidates)
    dist = np.linalg.norm(np.einsum('kij,ijd->kid',weights,points[f])-hint,axis=2)
    dist[weights.min(2)<0] = np.inf
    k,j = np.unravel_index(dist.argmin(),dist.shape)
    return j, weights[k,j]

from body_store import write_femur
anchors=[]
for name,hint in hints.items():
    j,w=project(hint)
    anchors.append((name,int(j),w))
write_femur(v,f,anchors)
print(len(v),len(f))
