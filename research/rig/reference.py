"""Right scapulothoracic excursion relative to 30 degrees. Verify Henninger fit and score Ludewig separately."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path
import csv
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation as R
from audit import sweep
from kinematics import bind, skeleton, AXES

ROOT = Path(__file__).parent
CACHE = Path('build/study')
BASE = ('https://raw.githubusercontent.com/Spartacus-shoulder-kinematics-dataset/'
        'shoulder-kinematics/ec0677cf0b8b7522dd64e44f6e20a0127e412544/spartacus/data/')
PLANES = ('Frontal','Sagittal','Scapular')
GRID = np.arange(30,121,5)
CHECKS = dict(zip(PLANES, (
    '924ae5b2cf4fbbf3ccf4a29a9757922f4daff6118b7402633e18bd106a6aaab0',
    '647292d1648303ec895c40e192a08eb6205366d6a44c528cfad8381738830cba',
    'a539034c9bf1df09d9af3b05b5a16571f4dba11a968d96abbe3f88c009e13b1d')))


def read(name):
    path = CACHE/name
    if not path.exists():
        path.parent.mkdir(exist_ok=True,parents=True)
        data = subprocess.check_output(['curl','-fsSL','--retry','2','--max-time','20',BASE+name])
        path.write_bytes(data)
    return path.read_bytes()


def channels(names, checksum):
    with ThreadPoolExecutor(6) as pool:
        blobs = list(pool.map(read,names))
    if sha256(b''.join(blobs)).hexdigest() != checksum:
        raise ValueError('Reference data checksum mismatch')
    return [np.loadtxt(b.decode('utf-8-sig').splitlines(),delimiter=',') for b in blobs]


def excursion(r):
    return r*r[0].inv()


def curves():
    names = [f'%2311_Ludewig_et_al/ST_{c}_elevation{p}.csv'
             for c in ('medRotation','protraction','tilt') for p in PLANES]
    data = channels(names,'4c89d91ec554ab209b64cfde389f568948e2d3d98355fedc5bd671ddad04ebd8')
    for k,p in enumerate(PLANES):
        assert all(np.array_equal(v[:,0],GRID) for v in data[k::3])
        # ISB YXZ in Avatelier axes: Y, Z, -X.
        angles = np.column_stack((data[k+3][:,1],data[k][:,1],-data[k+6][:,1]))
        ludewig = excursion(R.from_euler('YZX',angles,degrees=True))
        names = [f'%236_Henninger_et_al/6a_PA/ST_{c}_elevation{p}_{i}.csv'
                 for c in ('protraction','medRotation','tilt') for i in range(1,21)]
        rows = channels(names,CHECKS[p])
        subjects = []
        for i in range(20):
            triplet = rows[i::20]
            x = triplet[0][:,0]
            assert all(np.array_equal(v[:,0],x) for v in triplet)
            if x.min()>30 or x.max()<120:
                continue
            ix = x.argsort()
            y = np.column_stack([np.interp(GRID,x[ix],v[ix,1]) for v in triplet])
            subjects.append(excursion(R.from_euler('YZX',y*[1,1,-1],degrees=True)))
        yield p,ludewig,subjects


def main():
    j,parts,_ = bind(subprocess.check_output(['build/core/avatelier_motion','--bind-bones'],text=True))
    results = []
    for p,ref,subjects in curves():
        plane = {'Frontal':0,'Sagittal':90,'Scapular':35}[p]
        _,pose = sweep(plane)
        # Only Henninger contributes to the least-squares rotation vector.
        t = (GRID-30)/90
        observations = np.array([r.as_rotvec(degrees=True) for r in subjects])
        fitted = t @ observations.mean(axis=0) / (t @ t)
        np.testing.assert_allclose(fitted, AXES[(0,35,90).index(plane)], atol=1e-7, rtol=0)
        f,_ = skeleton(j,pose[GRID],np.zeros((len(GRID),3)))
        model = excursion(R.from_matrix(f['scapula.R'][:,:3,:3]))
        mean = R.from_rotvec(np.mean([r.as_rotvec() for r in subjects],axis=0))
        errors = [np.rad2deg((model*r.inv()).magnitude()) for r in (ref,mean)]
        # Exclude the common zero so the baseline cannot lower the RMS.
        rms = np.sqrt(np.mean(errors[0][1:]**2))
        if not rms < 5:
            raise AssertionError(f'{p} Ludewig RMS {rms:.3f} degrees')
        individual = np.array([np.rad2deg((model*r.inv()).magnitude()) for r in subjects])
        print(p, 'Ludewig RMS', round(rms,3), 'peak', round(errors[0].max(),3),
              'Henninger pooled RMS', round(np.sqrt(np.mean(individual[:,1:]**2)),3))
        print([r.as_rotvec(degrees=True)[-1].round(1) for r in [model,ref,mean]])
        results.append((p,model,ref,subjects,errors,f,parts,j))
    return results


def report(rows):
    import matplotlib.pyplot as plt
    import matplotlib.font_manager as fm
    from compare import raster, render
    from kinematics import apply
    from PIL import Image,ImageDraw,ImageFont
    import tempfile

    font='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    fm.fontManager.addfont(font)
    plt.rcParams['font.family']=fm.FontProperties(fname=font).get_name()
    fig,axes=plt.subplots(1,3,figsize=(12,4),sharey=True)
    with (ROOT/'reference.csv').open('w',newline='') as stream:
        writer=csv.writer(stream,lineterminator='\n')
        writer.writerow(['plane','angle_deg','Ludewig_error_deg','Henninger_mean_error_deg'])
        for ax,(p,model,ref,subjects,errors,*_),label in zip(axes,rows,['侧举','前举','肩胛平面上举']):
            values=np.array([np.degrees((model*r.inv()).magnitude()) for r in subjects])
            ax.fill_between(GRID,*np.percentile(values,[10,90],axis=0),color='#d8e8fa',label='Henninger 10–90%')
            for e,color,text in zip(errors,['#b94f24','#125795'],['Ludewig','Henninger']):
                ax.plot(GRID,e,color=color,lw=2,label=text)
            ax.set(xticks=[30,60,90,120],xlabel='抬臂角度 (°)',title=label,ylim=(0,22))
            ax.grid(alpha=.2)
            for x,a,b in zip(GRID,*errors):
                writer.writerow([p,x,round(a,3),round(b,3)])
    axes[0].set_ylabel('肩胛骨相对胸廓的三维转动误差 (°)')
    axes[0].legend(frameon=False,fontsize=9)
    fig.tight_layout()
    fig.savefig(ROOT/'reference.png',dpi=130)
    _,model,ref,subjects,_,f,parts,j=rows[1]
    ac=j['shoulder.R']+[.011,.020,-.018]
    centre=apply(f['clavicle.R'],ac)
    board=Image.new('RGB',(1050,570),'#131c28')
    pen=ImageDraw.Draw(board)
    face=ImageFont.truetype(font,20)
    pieces=[p for p in parts if p[0]=='scapula.R' or p[0].startswith('rib') or p[1]=='clavicle.R']
    with tempfile.TemporaryDirectory() as tmp:
        draw=raster(tmp)
        for row,(rot,title) in enumerate([(model,'当前模型'),(ref,'实测转动重放')]):
            m=f['scapula.R'].copy()
            m[:,:3,:3]=rot.as_matrix()@m[0,:3,:3]
            m[:,:3,3]=centre-m[:,:3,:3]@ac
            for col,i in enumerate((0,12,18)):
                x,y=350*col,280*row
                tile=render(draw,pieces,{**f,'scapula.R':m},i,centre[i]+[.06,-.066,0],(700,450),1920,True)
                board.paste(tile,(x,y+45))
                pen.text((x+16,y+9),f'{title}    /    前举 {GRID[i]}°',font=face,fill='white')
    board.save(ROOT/'reference-blade.png')


if __name__ == '__main__':
    report(main())
