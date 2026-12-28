"""Independent triangle-pair checks on the corrected display frames."""
import csv
from pathlib import Path
import subprocess
import tempfile
import numpy as np
from scipy.spatial.transform import Rotation
from PIL import Image, ImageDraw, ImageFont

from kinematics import apply, bind, exercise, skeleton
from contact import Shoulder, resolve, intersects, distance, model, fcl
from compare import raster, render


def sweep(plane, elevation=None):
    if plane == 'extension':
        angles = np.arange(61)
        lift = np.deg2rad(angles)
        plane = -90
        twist = np.full(len(angles),90)
    elif plane == 'horizontal':
        angles = np.arange(131)
        lift = np.full(len(angles), np.pi/2)
        plane = angles[:,None]
        twist = -angles
    elif plane == 'adduction':
        angles = np.arange(0,-31,-1)
        lift = np.deg2rad(angles)
        plane = 0
        twist = np.zeros(len(angles))
    elif elevation is None:
        angles = np.arange(181)
        lift = np.deg2rad(angles)
        twist = np.full(len(angles), -plane)
    else:
        angles = np.arange(-75,76)
        lift = np.full(len(angles), np.deg2rad(elevation))
        twist = angles
    pose = np.zeros((len(angles),22,3))
    for k, sign in enumerate((1,-1)):
        pose[:,13+k,2] = sign*(.15*lift-.45)
        arm = (Rotation.from_euler('y', -sign*plane, degrees=True)
               * Rotation.from_rotvec(np.outer(sign*(lift-np.pi/2), [0,0,1]))
               * Rotation.from_rotvec(np.outer(np.deg2rad(twist), [1,0,0])))
        pose[:,16+k] = (Rotation.from_rotvec(-pose[:,13+k])*arm).as_rotvec()
    return angles,pose


def compare(j, parts, frames, corrected, output):
    board = Image.new('RGB',(1200,660),'#131c28')
    pen = ImageDraw.Draw(board)
    font = ImageFont.truetype('DejaVuSans.ttf',17)
    with tempfile.TemporaryDirectory() as tmp:
        draw = raster(tmp)
        for row,(meshes,f) in enumerate([(parts,frames),corrected]):
            check = Shoulder(j,meshes,'.L')
            for col,i in enumerate([0,90,150,180]):
                check.place(f,i)
                gap = distance(check.arm,check.blade)[0]
                text = 'intersection' if intersects(check.arm,check.blade) else f'{gap:.2f} mm'
                centre = apply(frames['scapula.L'],j['shoulder.L'])[i]
                tile = render(draw,meshes,f,i,centre,(600,500),2300,True)
                board.paste(tile,(300*col,300*row+42))
                label = 'Input' if not row else 'Contact'
                pen.text((300*col+10,12+300*row),f'{label}   {i}°   /   {text}',font=font,fill='white')
    pen.text((12,615),'Left shoulder   /   Posterior view   /   Humerus to scapula   /   Minimum triangle distance',
             font=font,fill='#aac5df')
    board.save(output)


def audit(j, parts, writer, plane, elevation=None):
    if plane == 'exercise':
        pose, _, trans = exercise(j)
        angles = np.arange(len(pose))
    else:
        angles,pose = sweep(plane,elevation)
        trans = np.zeros((len(pose),3))
    frames,_ = skeleton(j,pose,trans)
    meshes,solved = resolve(j,parts,frames)
    if plane == 0 and elevation is None:
        compare(j,parts,frames,(meshes,solved),Path(__file__).with_name('contact.png'))
    ribs = [(v,t) for name,_,v,t,_ in meshes if name.startswith('rib')]
    offsets = np.cumsum([0]+[len(v) for v,_ in ribs])
    thorax = model(1000*np.vstack([v for v,_ in ribs]),
                   np.vstack([t+i for (_,t),i in zip(ribs,offsets)]))
    for side in ('.L','.R'):
        check = Shoulder(j,meshes,side)
        before = Shoulder(j,parts,side)
        delta = 1000*(solved['shoulder'+side]-frames['shoulder'+side])[:,:3,3]
        for parent,child in [('shoulder','elbow'),('radius','wrist')]:
            point = j[child+side]
            np.testing.assert_allclose(apply(solved[parent+side],point),
                                       apply(solved[child+side],point),atol=1e-9)
        for i,angle in enumerate(angles):
            check.place(solved,i)
            before.place(frames,i)
            rel = np.linalg.inv(solved['scapula'+side][i]) @ solved['upper_chest'][i]
            thorax.setTransform(fcl.Transform(rel[:3,:3],1000*rel[:3,3]-check.origin))
            rib_gap = distance(check.blade,thorax)[0]
            if rib_gap <= 0 or intersects(check.blade,thorax):
                raise AssertionError(('rib', plane,elevation,side,angle,rib_gap))
            if plane == "adduction" and rib_gap < 1.0:
                raise AssertionError(("adduction rib clearance",side,angle,rib_gap))
            def pairs(s):
                return [(s.arm,s.blade),(s.arm,s.collar),(s.blade,s.collar)]
            hits = [int(intersects(a,b)) for a,b in pairs(before)]
            gap = [distance(a,b)[0] for a,b in pairs(check)]
            socket = distance(check.arm,check.socket)[0]
            if min(gap)<.5 or not 1.25<=socket<=2.15 or any(intersects(a,b) for a,b in pairs(check)):
                raise AssertionError((plane,elevation,side,angle,gap,socket))
            shift = np.linalg.norm(delta[i])
            step = np.linalg.norm(delta[i]-delta[max(0,i-1)])
            writer.writerow([plane,elevation,side,angle,*hits,*np.round([*gap,socket,shift,step,rib_gap],5)])
    print('passed',plane,elevation,len(angles)*2,flush=True)


if __name__ == '__main__':
    joints,parts,_ = bind(subprocess.check_output(['build/core/avatelier_motion','--bind-bones'],text=True))
    for filename, tests in [
        ('contact.csv', [(k,None) for k in (0,35,90)] + [(0,k) for k in (0,45,90,135,180)]),
        ('additional.csv', [(k,None) for k in ('extension','horizontal','adduction','exercise')])
    ]:
        with Path(__file__).with_name(filename).open('w',newline='') as log:
            writer = csv.writer(log,lineterminator='\n')
            writer.writerow(['plane','fixed_lift','side','angle','input_HS_hit','input_HC_hit','input_SC_hit',
                             'HS_mm','HC_mm','SC_mm','socket_mm','shift_mm','step_mm','rib_mm'])
            for plane,lift in tests:
                audit(joints,parts,writer,plane,lift)
