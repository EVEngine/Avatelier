"""Replay recovered kinematics through the native passive tissue solver."""
import subprocess
import numpy as np
from kinematics import bind, exercise, skeleton
from contact import resolve


def sample(process, frames, i, drive):
    rows = [f'{len(frames)} {drive}']
    for name, matrices in frames.items():
        m = matrices[i]
        values = np.r_[m[:3,:3].T.ravel(), 1000*m[:3,3]]
        rows.append(name+' '+' '.join(map(str,values)))
    process.stdin.write(('\n'.join(rows)+'\n').encode())
    process.stdin.flush()
    stream = process.stdout
    header = stream.readline().split()
    if len(header) != 6:
        raise RuntimeError('tissue solver stopped before completing sample')
    muscles, tendons, contacts, slip, inversions, nv = header
    meshes = []
    for k in range(int(muscles)+int(tendons)):
        name,n,t = stream.readline().decode().split()
        v = np.frombuffer(stream.read(12*int(n)), np.float32).reshape(-1,3)
        faces = np.frombuffer(stream.read(12*int(t)), np.int32).reshape(-1,3)
        if faces.min()<0 or faces.max()>=len(v) or not np.isfinite(v).all():
            raise ValueError(name)
        color = 0xc64d42 if k < int(muscles) else 0xffde9c
        meshes.append((name, 'world', v, faces, color))
    slide = np.frombuffer(stream.read(12*int(nv)), np.float32).reshape(int(nv),3)
    if not np.isfinite(slide).all() or not len(slide):
        raise ValueError('missing or nonfinite fascia displacement')
    return meshes, slide, (int(muscles),int(tendons),int(contacts),float(slip),int(inversions))


def inputs():
    obj = subprocess.check_output(['build/core/avatelier_motion','--bind-bones'], text=True)
    joints, bones, credits = bind(obj)
    pose, fps, trans = exercise(joints)
    frames, _ = skeleton(joints,pose,trans)
    bones, frames = resolve(joints, bones, frames)
    return bones, frames, credits


def main():
    from pathlib import Path
    import csv
    import tempfile
    from PIL import Image, ImageDraw, ImageFont
    from compare import raster, render

    folder = Path(__file__).parent
    bones, frames, _ = inputs()
    frames['world'] = np.broadcast_to(np.eye(4), frames['pelvis'].shape)
    font = ImageFont.truetype('DejaVuSans.ttf', 18)
    board = Image.new('RGB', (1440, 960), '#131c28')
    pen = ImageDraw.Draw(board)
    with tempfile.TemporaryDirectory() as tmp, (folder/'tissue.csv').open('w',newline='') as log, \
         subprocess.Popen(['build/core/tissue_replay'],stdin=subprocess.PIPE,stdout=subprocess.PIPE) as proc:
        draw = raster(tmp)
        writer = csv.writer(log, lineterminator='\n')
        writer.writerow(['seconds','drive','muscles','tendons','contacts','contact_slip_mm',
                         'inversions','interface_vertices','max_interface_slide_mm'])
        for i in range(0,361,30):
            drive = .5+.5*np.cos(np.pi*np.clip((i/60-3)/1.45,-1,1))
            meshes, slide, stats = sample(proc,frames,i,drive)
            peak = float(np.linalg.norm(slide,axis=1).max())
            writer.writerow([i/60,drive,*stats,len(slide),peak])
            log.flush()
            print(i,stats,peak,flush=True)
            if i in (0,90,180,270):
                x = (i//90)*360
                for row, parts in enumerate([bones, bones+meshes]):
                    tile = render(draw,parts,frames,i,[0,1.03,0],(720,860),388,False)
                    board.paste(tile,(x,45+row*448))
                pen.text((x+25,15),f'{i/60:.1f} s   /   '+['Start','Squat','Reach','Turn'][i//90],
                         font=font,fill='#eef5ff')
        pen.text((25,927),'Same transforms   /   Bone only above   /   Muscle and tendon below   /   Synthetic input',
                 font=font,fill='#aac5df')
        board.save(folder/'tissue.png')
    if proc.returncode:
        raise SystemExit(proc.returncode)


if __name__ == '__main__':
    main()
