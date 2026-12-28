"""Diagnostic only. Test one degree of display-bone registration at the elbow."""
import csv
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray

from compare import render, raster
from kinematics import apply, bind, skeleton


def distance_field(vertices, faces):
    points = vtk.vtkPoints()
    points.SetData(numpy_to_vtk(vertices, deep=True))
    cells = vtk.vtkCellArray()
    cells.SetCells(len(faces), numpy_to_vtkIdTypeArray(
        np.c_[np.full(len(faces), 3, np.int64), faces].ravel(), deep=True))
    poly = vtk.vtkPolyData()
    poly.SetPoints(points)
    poly.SetPolys(cells)
    field = vtk.vtkImplicitPolyDataDistance()
    field.SetInput(poly)
    return field


def main():
    j, parts, _ = bind(subprocess.check_output(['build/core/avatelier_motion', '--bind-bones'], text=True))
    angles = np.arange(0,181,5)
    lift = np.deg2rad(angles)
    pose = np.zeros((len(lift),22,3))
    for k, sign in enumerate((1,-1)):
        pose[:,13+k,2] = sign*(.15*lift-.45)
        pose[:,16+k,2] = sign*(lift-np.pi/2)-pose[:,13+k,2]
    frames, _ = skeleton(j,pose,np.zeros((len(lift),3)))
    adjusted = parts.copy()
    folder = Path(__file__).parent
    board = Image.new('RGB',(1080,650),'#131c28')
    pen = ImageDraw.Draw(board)
    font = ImageFont.truetype('DejaVuSans.ttf',17)
    with tempfile.TemporaryDirectory() as tmp, (folder/'surface.csv').open('w',newline='') as out:
        draw = raster(tmp)
        writer = csv.writer(out,lineterminator='\n')
        writer.writerow(['side','degrees','original_mm','trial_mm'])
        for side,sign in [('.L',1),('.R',-1)]:
            index = {p[0]:i for i,p in enumerate(parts)}
            _,_,v,t,_ = parts[index['scapula'+side]]
            field = distance_field(v*1000,t)
            h = index['humerus'+side]
            name,owner,arm,faces,color = parts[h]
            elbow = j['elbow'+side]
            turn = Rotation.from_euler('z',-sign,degrees=True)
            trial = turn.apply(arm-elbow)+elbow
            adjusted[h] = (name,owner,trial,faces,color)
            mask = np.linalg.norm(arm-j['shoulder'+side],axis=1)<.060
            relative = np.linalg.inv(frames['scapula'+side]) @ frames[owner]
            for i,angle in enumerate(angles):
                values = []
                for row,mesh in enumerate((arm,trial)):
                    sample = mesh[mask] @ relative[i,:3,:3].T + relative[i,:3,3]
                    gap = min(field.EvaluateFunction(x) for x in 1000*sample)
                    values.append(round(gap,4))
                    if side == '.L' and angle in (0,150,180):
                        x,y = (0,150,180).index(angle)*360,row*300
                        centre = apply(frames[owner],j['shoulder.L'])[i]
                        tile = render(draw,adjusted if row else parts,frames,i,centre,(720,510),3000,True)
                        board.paste(tile,(x,y+40))
                        label = 'Trial' if row else 'Original'
                        pen.text((x+15,y+10),f'{label}   /   {angle}°   /   {gap:+.2f} mm',font=font,fill='white')
                writer.writerow([side,angle,*values])
    pen.text((15,615),'Left humerus to scapula    /    Minimum signed sample distance    /    Negative = inside',
             font=font,fill='#a3bbce')
    board.save(folder/'surface.png')


if __name__ == '__main__':
    main()
