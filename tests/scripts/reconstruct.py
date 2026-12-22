"""Reconstruct adult MakeHuman references using Avatelier bind quads."""
import argparse
import json
import urllib.request
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates
from scipy.spatial import cKDTree

from proportion_sheet import read_glb, silhouette
from PIL import Image, ImageDraw, ImageFont

REV = "a8bc2d54ff0ac92e78ff71431b1023eda42bf482"
ROOT = f"https://raw.githubusercontent.com/makehumancommunity/makehuman/{REV}/makehuman/data/"


def reference(folder, sex):
    def asset(rel):
        path = folder / Path(rel).name
        if not path.exists():
            with urllib.request.urlopen(ROOT + rel, timeout=60) as stream:
                data = stream.read()
            if b"released as CC0" not in data[:512]:
                raise ValueError(rel)
            path.write_bytes(data)
        return path

    verts, groups = [], {}
    for line in asset("3dobjs/base.obj").read_text().splitlines():
        if line.startswith("v "):
            verts.append(line.split()[1:])
        elif line.startswith("g "):
            faces = groups.setdefault(line.split()[1], [])
        elif line.startswith("f "):
            faces.append([int(w.split("/")[0])-1 for w in line.split()[1:]])
    pts = np.array(verts, float)
    for group in ("asian", "african", "caucasian"):
        target = np.loadtxt(asset(f"targets/macrodetails/{group}-{sex}-young.target"))
        pts[target[:, 0].astype(int)] += target[:, 1:] / 3
    ids, flat = np.unique(np.array(groups["body"]), return_inverse=True)
    surface = pts[ids]
    origin = np.array([0, surface[:, 1].min(), pts[groups["joint-pelvis"]].mean((0, 1))[2]])
    pts = (pts-origin) * (1750 / np.ptp(surface[:, 1]))
    joints = {k[6:]: pts[np.unique(f)].mean(0) for k, f in groups.items() if k.startswith("joint-")}
    return pts[ids], flat.reshape(-1, 4), joints


def align(doc, array, joints, target):
    """Pose the procedural mesh with its own blend weights, in millimetres."""
    from scipy.spatial.transform import Rotation
    attrs = doc["meshes"][0]["primitives"][0]["attributes"]
    p = array(attrs["POSITION"]).astype(float)*1000
    weights = array(attrs["WEIGHTS_0"])
    indices = array(attrs["JOINTS_0"])
    names = [doc["nodes"][i]["name"] for i in doc["skins"][0]["joints"]]
    out = p.copy()
    for side, sign in (("L", 1), ("R", -1)):
        suffix = "." + side
        get = lambda k: target[side.lower()+"-"+k]
        src = lambda k: joints[k+suffix]
        def rotate_segment(a, b, dest, end, bones):
            mask = np.isin(indices, [names.index(n+suffix) for n in bones])
            weight = (mask*weights).sum(1)
            use = weight > 0
            direction = src(b)-src(a)
            rot = Rotation.align_vectors(end-dest, direction)[0]
            if a == "wrist":
                rot = Rotation.align_vectors(
                    [end-dest, get("finger-2-4")-get("finger-5-4")],
                    [direction, src("index3")-src("little3")], weights=[np.inf, 1])[0]
            d = p[use] - src(a)
            stretch = np.linalg.norm(end-dest)/np.linalg.norm(direction)
            d += np.outer(d @ direction, direction)*(stretch-1)/(direction @ direction)
            out[use] += weight[use,None]*(rot.apply(d)+dest-p[use])
        rotate_segment("shoulder","elbow",get("shoulder"),get("elbow"),["shoulder"])
        rotate_segment("elbow","wrist",get("elbow"),get("hand"),["elbow"])
        hand = [n[:-2] for n in names if n.endswith(suffix) and n.startswith(
            ("hand","wrist","thumb","index","middle","ring","little"))]
        rotate_segment("wrist","middle3",get("hand"),get("finger-3-4"),hand)
        # Move the foot as a unit. The source ankle and reference ankle
        # use different pivot heights, so use only their lateral offset.
        def smooth(t):
            t = np.clip(t,0,1)
            return t*t*(3-2*t)
        influence = smooth(sign*p[:,0]/20)*smooth((1060-p[:,1])/270)*smooth((240-abs(p[:,0]))/62)
        out[:,0] += influence*np.interp(p[:,1],[120,490,900],
            [get(k)[0]-src(n)[0] for k,n in zip(("ankle","knee","upper-leg"),("ankle","knee","hip"))])
    out[:,2] += np.interp(p[:,1],[100,900,1400,1600,1750],[10,0,0,36,38])
    return out


def samples(vertices, quads, count, seed):
    triangles = quads[:, [[0,1,2],[2,3,0]]].reshape(-1,3)
    a,b,c = vertices[triangles].transpose(1,0,2)
    area = np.linalg.norm(np.cross(b-a,c-a),axis=1)
    rng = np.random.default_rng(seed)
    ids = rng.choice(len(area), count, p=area/area.sum())
    w = rng.dirichlet([1,1,1], count)
    return (vertices[triangles[ids]]*w[:,:,None]).sum(1)


def fit(points, faces, target, quads, tracks=None, radii=None):
    """Coarse-to-fine symmetric registration with smoothed displacement grids."""
    src = samples(points,faces,85000,11)
    dst = samples(target,quads,110000,12)
    tree = cKDTree(dst)
    whole = np.vstack((src,points)) if tracks is None else np.vstack((src,points,tracks))
    for radius in radii or (70,55,43,35,28,23,19,16,13,11,9,8,7,6):
        src = whole[:len(src)]
        d, i = tree.query(src,workers=4)
        e, j = cKDTree(src).query(dst,workers=4)
        at = np.vstack((src,src[j]))
        shift = np.vstack((dst[i]-src,dst-src[j]))
        # Limit outlier influence and keep each displacement smaller than
        # the neighbourhood over which it is blended.
        dist = np.r_[d,e]
        weight = 1/(1+(dist/(2*radius))**2)
        shift *= np.minimum(.84,.63*radius/np.maximum(dist,.001))[:,None]
        step = radius*1.2
        origin = whole.min(0)-step*3
        shape = np.ceil((whole.max(0)-origin)/step).astype(int)+4
        k = np.ravel_multi_index(np.rint((at-origin)/step).astype(int).T,shape)
        def field(values):
            grid = np.bincount(k,weights=weight*values,minlength=shape.prod()).reshape(shape)
            return gaussian_filter(grid, .95)
        density = field(1)+.012
        coords = ((whole-origin)/step).T
        for axis in range(3):
            whole[:,axis] += map_coordinates(field(shift[:,axis])/density,coords,order=1)
    result = whole[len(src):len(src)+len(points)]
    if radii is None:
        whole[:,1] -= result[:,1].min()
        whole *= 1750/np.ptp(result[:,1])
    if tracks is not None:
        tracks[:] = whole[len(src)+len(points):]
    return result


def relax(points, faces):
    """Relax only sharply folded quads and their immediate neighbours."""
    for _ in range(30):
        a,b,c,d = points[faces].transpose(1,0,2)
        n,m = np.cross(b-a,c-a),np.cross(c-a,d-a)
        bad = (n*m).sum(1) < .1*np.linalg.norm(n,axis=1)*np.linalg.norm(m,axis=1)
        if not bad.any():
            return
        ids = np.unique(faces[bad])
        patch = faces[np.isin(faces,ids).any(1)]
        for i in ids:
            rows, cols = np.where(patch == i)
            neighbours = patch[rows,(cols+1)%4]
            points[i] += .3*(points[neighbours].mean(0)-points[i])
    raise ValueError("Unresolved folded quad")


def write(path, v, f):
    with path.open("w") as stream:
        np.savetxt(stream,v/1000,fmt="v %.9f %.9f %.9f")
        np.savetxt(stream,f+1,fmt="f %d %d %d %d")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pair",type=Path)
    parser.add_argument("out",type=Path)
    args=parser.parse_args()
    out=args.out
    out.mkdir(parents=True,exist_ok=True)
    sheet=Image.new("RGB",(1440,940),"#f3f6f7")
    draw=ImageDraw.Draw(sheet)
    report={}
    for row,sex in enumerate(("male","female")):
        ref,q,j=reference(out,sex)
        doc,array,rig=read_glb(args.pair/(sex+".glb"))
        start=align(doc,array,rig,j)
        with (args.pair/(sex+".obj")).open() as obj:
            faces=np.array([line.split()[1:] for line in obj if line.startswith("f ")],int)-1
        write(out/(sex+"-reference.obj"),ref,q)
        fitted=fit(start,faces,ref,q)
        relax(fitted,faces)
        write(out/(sex+"-reconstructed.obj"),fitted,faces)
        holdout=samples(ref,q,160000,50)
        report[sex]={}
        masks = {}
        for col,(name,v,f) in enumerate([("Reference",ref,q),("Aligned",start,faces),("Rebuilt",fitted,faces)]):
            if col:
                cloud=samples(v,f,160000,51)
                distance=np.r_[cKDTree(holdout).query(cloud,workers=4)[0],
                               cKDTree(cloud).query(holdout,workers=4)[0]]
                report[sex][name]=dict(mean_mm=distance.mean(),p95_mm=np.percentile(distance,95))
            tri=f[:,[[0,1,2],[2,3,0]]].reshape(-1,3)
            for view,xyz in enumerate((v,v[:,[2,1,0]]*[-1,1,1])):
                mask=silhouette(xyz,tri,.195)
                binary = np.asarray(mask)>127
                if not col:
                    masks[view] = binary
                else:
                    report[sex][name][("front_iou","side_iou")[view]] = (
                        np.count_nonzero(binary & masks[view])/np.count_nonzero(binary | masks[view]))
                x,y=col*480+240*view,row*470
                sheet.paste(("#536780","#9b6550","#19746b")[col],(x,y,x+240,y+408),mask)
            draw.text((col*480+240,y+430),sex.title()+" / "+name,"#234052",ImageFont.load_default(size=21),anchor="mm")
        print(sex,report[sex],flush=True)
        sheet.save(out/"silhouettes.png")
        (out/"errors.json").write_text(json.dumps(report,indent=2))


if __name__=="__main__":
    main()
