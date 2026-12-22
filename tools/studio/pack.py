"""Pack matched Avatelier GLBs into the native workbench preview streams."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tests" / "scripts"))
from proportion_sheet import read_glb


def restore_hands(src, xyz, normals, faces, ids, names, weights, joints):
    # Whole-body surface fitting can pull neighbouring fingertips together.
    # Transfer the matched pre-fit surface and pivots in one rigid frame per hand.
    neutral = src.with_name(src.name.replace("-layers.glb", "-neutral.glb"))
    doc, array, bind = read_glb(neutral)
    body = doc["meshes"][0]["primitives"][0]
    attr = body["attributes"]
    bones = [doc["nodes"][i]["name"] for i in doc["skins"][0]["joints"]]
    if (bones != names or not np.array_equal(ids, array(attr["JOINTS_0"]))
            or not np.array_equal(faces, array(body["indices"]))):
        raise ValueError(f"{neutral} has incompatible hand topology or skin")
    rest = array(attr["POSITION"]).astype(float) * 1000
    normal = array(attr["NORMAL"])
    skin = array(attr["WEIGHTS_0"])
    for side in (".L", ".R"):
        def frame(j):
            root = (j["middle1"+side] + j["ring1"+side]) / 2
            axis = root - j["wrist"+side]
            axis /= np.linalg.norm(axis)
            back = np.cross(axis, j["index1"+side] - j["little1"+side])
            back /= np.linalg.norm(back)
            return np.stack([axis, np.cross(back, axis), back])
        source = frame(bind)
        rotate = source.T @ frame(joints)
        wrist = joints["wrist"+side]
        digits = [k for k in names if k.endswith(side) and
                  k.startswith(("thumb", "index", "middle", "ring", "little"))]
        hand = digits + ["hand"+side, "wrist"+side]
        mask = np.isin(ids, [names.index(k) for k in hand])
        sel = (mask * skin).sum(1) > 0
        delta = rest[sel] - bind["wrist"+side]
        # Blend across the proximal palm, finishing before the thumb web.
        u = np.clip((delta @ source[0]) / 38, 0, 1)[:, None]
        t = u*u*(3-2*u)
        xyz[sel] += t * ((delta @ rotate + wrist)/1000 - xyz[sel])
        n = normals[sel] + t * (normal[sel] @ rotate - normals[sel])
        normals[sel] = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-8)
        weights[sel] += t * (skin[sel] - weights[sel])
        for key in digits:
            joints[key] = (bind[key] - bind["wrist"+side]) @ rotate + wrist


def pack(src, dst):
    doc, array, joints = read_glb(src)
    mesh = doc['meshes'][0]
    body, eyes = mesh['primitives']
    attr = body['attributes']
    xyz = array(attr['POSITION']).copy()
    ids = array(attr['JOINTS_0'])
    weights = array(attr['WEIGHTS_0']).copy()
    names = [doc['nodes'][i]['name'] for i in doc['skins'][0]['joints']]
    normals = array(attr['NORMAL']).copy()
    restore_hands(src, xyz, normals, array(body['indices']), ids, names, weights, joints)
    def influence(prefix):
        mask = np.array([n.startswith(prefix) for n in names])
        return (mask[ids]*weights).sum(axis=1)
    arms = influence(('shoulder.', 'elbow.', 'wrist.', 'hand.', 'thumb', 'little', 'middle', 'ring', 'index'))
    legs = influence(('hip.', 'knee.', 'ankle.', 'toe'))
    eye = np.zeros(len(xyz))
    eye[array(eyes['indices'])] = 1
    # Keep the baked eye pigment but remove facial hair from the skin example.
    colors = array(attr['COLOR_0']).copy()
    if 'detailSource' in mesh['extras']:
        import struct
        data = src.read_bytes()
        offset = 28+struct.unpack_from('<I', data, 12)[0]
        view = doc['bufferViews'][mesh['extras']['detailSource']]
        original = np.frombuffer(data, '<f4', colors.size, offset+view['byteOffset']).reshape(colors.shape)
        colors[eye == 0] = original[eye == 0]
    with dst.open('wb') as f:
        def write(data, dtype='<f4'):
            np.asarray(data, dtype=dtype).tofile(f)
        def geometry(v, n, faces):
            write([len(v), faces.size], '<u4')
            write(v)
            write(n)
            write(faces, '<u4')
        f.write(b'AVA2')
        geometry(xyz, normals, np.vstack([array(p['indices']) for p in [body, eyes]]))
        write(colors)
        write(np.column_stack([arms, legs, eye]))
        for i in [*range(27,42), 8, 12, 22, 24, 26, 3]:
            def delta(key):
                d = array(body['targets'][i][key])
                if i in (8,12):
                    d = d + array(body['targets'][i+1][key])
                return d
            pos, normal = delta('POSITION'), delta('NORMAL')
            sel = np.flatnonzero(np.any(pos,axis=1)|np.any(normal,axis=1))
            write([len(sel)], '<u4')
            write(sel, '<u4')
            write(pos[sel])
            write(normal[sel])
        for layer in ['bones','muscles']:
            p = doc['meshes'][mesh['extras']['anatomy'][layer]]['primitives'][0]
            geometry(array(p['attributes']['POSITION']), array(p['attributes']['NORMAL']), array(p['indices']))
        write(joints['head']/1000)
        # Keep AVA2 readable by older hosts. The optional hand section uses
        # Studio palette indices 17..46 and the original four GLB influences.
        keys = [f"{digit}{k}.{side}" for side in "LR"
                for digit in ("thumb","index","middle","ring","little") for k in range(1,4)]
        f.write(b"HND1")
        write(np.array([joints[key] for key in keys])/1000)
        mapping = np.array([17 + keys.index(name) if name in keys else
                            (10 if name.endswith(".R") else 7) for name in names])
        mapped = mapping[ids]
        sel = np.flatnonzero(((mapped >= 17) & (weights > 0)).any(axis=1))
        write([len(sel)], "<u4")
        write(sel, "<u4")
        write(mapped[sel], "<u2")
        write(weights[sel])
    credits = doc['meshes'][mesh['extras']['anatomy']['bones']]['extras']['credits']
    dst.with_name('CREDITS.txt').write_text(credits+'\nAdditional adaptation: local affine fitting and interactive proportion adjustment.\n',encoding='utf8')
    print(src, dst.stat().st_size)


if __name__ == '__main__':
    for sex in ['male', 'female']:
        pack(Path(sys.argv[1])/(sex+'-layers.glb'), Path(sys.argv[2])/(sex+'.bin'))
