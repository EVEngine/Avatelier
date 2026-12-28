"""Check SC interpolation and model-length landmark proxies against Ludewig."""
import csv
import subprocess
import numpy as np
from scipy.spatial.transform import Rotation as R
from reference import GRID, PLANES, ROOT, channels, curves, excursion
from audit import sweep
from kinematics import apply, bind, skeleton, SC_COEFF


def references():
    names = [f'%2311_Ludewig_et_al/SC_{c}_elevation{p}.csv'
             for c in ('protraction','elevation','rotation') for p in PLANES]
    data = channels(names,'ca0cae2b7e9b629e3a1dd59d7840c226ca21d30e48182a714c7e854c45e7dde2')
    for k in range(3):
        assert all(np.array_equal(d[:,0],GRID) for d in data[k::3])
        angles = np.column_stack([d[:,1] for d in data[k::3]])*[1,1,-1]
        yield excursion(R.from_euler('YZX',angles,degrees=True))


def check():
    j,parts,_ = bind(subprocess.check_output(['build/core/avatelier_motion','--bind-bones'],text=True))
    sc = j['clavicle.R']
    ac = j['shoulder.R']+[.011,.020,-.018]
    vertices = np.vstack([p[2] for p in parts if p[0]=='scapula.R'])
    tip = vertices[vertices[:,1].argmin()]
    t = (GRID-30)/90
    design = np.c_[t,t*t]
    w = np.clip((GRID-30)/65,0,1)
    prior = R.from_euler('YZ',np.c_[9.8*(1-w*w*(3-2*w)), -.15*GRID],degrees=True)
    rows = []
    for k,((plane,st,_),ref) in enumerate(zip(curves(),references())):
        coef = np.linalg.lstsq(design[::2],ref.as_rotvec(degrees=True)[::2],rcond=None)[0]
        np.testing.assert_allclose(coef,SC_COEFF[[0,2,1][k]],atol=6e-6)
        _,q = sweep([0,90,35][k])
        f,_ = skeleton(j,q[GRID],np.zeros((len(GRID),3)))
        clav = f['clavicle.R']
        actual = apply(clav,ac)
        offset = apply(f['scapula.R'],tip)-actual
        np.testing.assert_allclose(np.linalg.norm(actual-sc,axis=1),np.linalg.norm(ac-sc))
        errors = []
        for rot,pos in [(prior,sc+prior.apply(ac-sc)),(R.from_matrix(clav[:,:3,:3]),actual)]:
            delta = pos-(sc+ref.apply(pos[0]-sc))
            errors.extend([np.rad2deg((excursion(rot)*ref.inv()).magnitude()),
                           1000*np.linalg.norm(delta,axis=1),
                           1000*np.linalg.norm(delta+offset-st.apply(offset[0]),axis=1)])
        rms = np.sqrt(np.mean(np.array(errors)[:,1::2]**2,axis=1))
        print(plane,rms)
        assert np.all(rms[3:] < rms[:3]) and rms[3] < 5
        rows.extend([plane,angle,'test' if i%2 else 'fit',*values]
                    for i,(angle,*values) in enumerate(zip(GRID,*errors)))
    with (ROOT/'girdle.csv').open('w') as out:
        writer = csv.writer(out,lineterminator='\n')
        writer.writerow('plane,elevation,split,old_sc_deg,old_ac_mm,old_tip_mm,sc_deg,ac_mm,tip_mm'.split(','))
        writer.writerows(rows)


if __name__ == '__main__':
    check()
