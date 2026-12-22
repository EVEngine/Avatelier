"""Build the display-only skeleton from DBCLS BodyParts3D 4.0. See docs/design/studies/display-bones.md."""
import hashlib
from pathlib import Path
import sys
import zipfile
import numpy as np

order = 'first second third fourth fifth sixth seventh eighth ninth tenth eleventh twelfth'.split()
def parts():
    yield 'hyoid', 'hyoid bone'
    yield 'manubrium', 'manubrium'
    yield 'sternum', 'body of sternum'
    yield 'xiphoid', 'xiphoid process'
    for col, count, name in [('C',7,'cervical'),('T',12,'thoracic'),('L',5,'lumbar')]:
        for i in range(count):
            key = col + str(i+1)
            yield key, {'C1':'atlas','C2':'axis'}.get(key,order[i]+' '+name+' vertebra')
    for i,k in enumerate(order):
        yield 'rib'+str(i+1)+'.L', 'left '+k+' rib'
    for k in 'scapula clavicle humerus ulna radius patella scaphoid lunate triquetrum pisiform trapezium trapezoid capitate hamate talus calcaneus navicular cuboid'.split():
        yield k+'.L', {'triquetrum':'left triquetral','navicular':'navicular bone of left foot','cuboid':'left cuboid bone'}.get(k,'left '+k)
    for k in ['medial','intermediate','lateral']:
        yield 'cuneiform_'+k+'.L','left '+k+' cuneiform bone'
    for i,digit in enumerate('thumb index middle ring little'.split()):
        yield 'metacarpal_'+digit+'.L','left '+order[i]+' metacarpal bone'
        yield 'metatarsal_'+str(i+1)+'.L','left '+order[i]+' metatarsal bone'
        for j in ['proximal','middle','distal']:
            if not i and j=='middle':
                continue
            yield 'finger_'+j+'_'+digit+'.L',j+' phalanx of left '+(digit+' finger' if i else digit)
            yield 'toe_'+j+'_'+str(i+1)+'.L',j+' phalanx of left '+['big','second','third','fourth','little'][i]+' toe'

def read(z,fid):
    data=z.read('partof_BP3D_4.0_obj_99/'+fid+'.obj').decode().splitlines()
    v=np.array([line.split()[1:] for line in data if line.startswith('v ')],float)
    f=np.array([[int(x.split('/')[0])-1 for x in line.split()[1:]] for line in data if line.startswith('f ')])
    v,ids=np.unique(v,axis=0,return_inverse=True)
    return v[:,[0,2,1]]*[1,1,-1],ids[f]
def load(root):
    index={}
    assert hashlib.sha256((root/'bp-elements.txt').read_bytes()).hexdigest()=='3f5f6df1028eb122b30de77c711597b6bb8e5541658e5985859fd228adbf88ea'
    for line in (root/'bp-elements.txt').read_text(encoding='utf8').splitlines()[1:]:
        _,key,fid=line.split('\t')
        index[key]=fid
    with zipfile.ZipFile(root/'bp.zip') as z:
        for name,key in parts():
            fid=index[key]
            yield name,fid,*read(z,fid)
def coccyx(root):
    import json
    b=(root/'coccyx.glb').read_bytes()
    assert hashlib.sha256(b).hexdigest()=='72fa94323fd93d6f5ce8dff545dfc3a040016d0ce0326521bdd47a681e53c243'
    end=20+int.from_bytes(b[12:16],'little')
    d=json.loads(b[20:end])
    def values(i):
        info=d['accessors'][i]
        offset=end+8+d['bufferViews'][info['bufferView']]['byteOffset']+info['byteOffset']
        return np.frombuffer(b, {5126:'<f4',5123:'<u2',5125:'<u4'}[info['componentType']],count=info['count']*(3 if not i else 1),offset=offset)
    v,ids=np.unique(values(0).reshape(-1,3),axis=0,return_inverse=True)
    return v.astype(float),ids[values(3).reshape(-1,3)]
def ears(root):
    import struct,zlib
    data=(root/'ear-bones.bin').read_bytes()
    assert hashlib.sha256(data).hexdigest()=='736e398ddf64cde20bfba3c43df9bc2658a061e85eaf9002ba42a114e096b596'
    for key in ('malleus','incus','stapes'):
        crc,size=struct.unpack_from('<II',data,14)
        n,m=struct.unpack_from('<HH',data,26)
        end=30+n+m+size
        header,raw=zlib.decompress(data[30+n+m:end],-15).split(b'end_header\n')
        assert zlib.crc32(header+b'end_header\n'+raw)==crc
        count=int(header.split(b'element vertex ')[1].split()[0])
        v=np.frombuffer(raw,'3f4',count=count).astype(float)
        f=np.frombuffer(raw,'u1,3i4',offset=12*count)['f1'].astype(int)
        yield key+'.L','OpenEar', (v-[24,20,31])*[1,-1,-1]+[49,81,-9],f
        data=data[end:]

def normalise(name,v):
    # For long bones store two transverse coordinates and a joint-to-joint
    # parameter. All other parts retain the source anatomical orientation.
    key=name.split('.')[0]
    shaft=key in ('humerus','ulna','radius') or key.startswith(('metacarpal_','finger_','metatarsal_','toe_'))
    if shaft:
        axis=np.linalg.svd(v-v.mean(0),full_matrices=False)[2][0]
        toes=key.startswith(('toe_','metatarsal_'))
        if (axis[2] if toes else -axis[1])<0:
            axis=-axis
        u=np.cross(axis,[0,1,0] if toes else [0,0,1])
        u/=np.linalg.norm(u)
        v=(v-v.mean(0))@np.column_stack([u,np.cross(axis,u),axis])
    lo=v.min(0)
    span=v.max(0)-lo
    return np.rint((v-lo)/span*65535).astype(int),lo,span,shaft

def bake(root):
    assert hashlib.sha256((root/'bp.zip').read_bytes()).hexdigest()=='1fba9424c85fafa28ccebf939fd4a6b36cce216f51ae5936f790b0419cccee11'
    from body_store import write_display
    records=[]
    triples=[]
    for key,fid,v,f in [*load(root),('coccyx','Mint',*coccyx(root)),*ears(root)]:
        q,lo,span,shaft=normalise(key,v)
        a,b,c=q[f].astype(float).transpose(1,0,2)
        if np.sum(a*np.cross(b,c))<0:
            f=f[:,[0,2,1]]
        assert np.linalg.norm(np.cross(b-a,c-a),axis=1).min()>0,key
        e=np.vstack([f[:,[i,(i+1)%3]] for i in range(3)])
        assert len(np.unique(e,axis=0))==len(e) and len(np.unique(np.sort(e,axis=1),axis=0))*2==len(e), key
        records.append((key,len(q),len(f),lo,span,bool(shaft)))
        triples.extend(map(tuple,q))
        triples.extend(map(tuple,f))
    write_display(triples, records)
    print(len(records),sum(r[1] for r in records),sum(r[2] for r in records))
if __name__=='__main__':
    bake(Path(sys.argv[1]))
