"""Render avatelier_contact output: python tests/scripts/render_contact.py build/contact.bin build/contact"""
import sys
import cv2
import numpy as np
import moderngl as gl
import imageio_ffmpeg as ff

src = open(sys.argv[1], 'rb')
prefix = sys.argv[2]


def read(n, dtype='f4'):
    return np.fromfile(src, dtype, n)


def normals(p, f):
    a, b, c = p[f].transpose(1, 0, 2)
    n = np.zeros_like(p)
    area = np.cross(b-a, c-a)
    for i in f.T:
        np.add.at(n, i, area)
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)


nv, nf = read(2, 'i4')
body = read(3*nv).reshape(-1, 3)
faces = read(3*nf, 'i4').reshape(-1, 3)
ctx = gl.create_standalone_context()
ctx.enable(gl.DEPTH_TEST)
program = ctx.program(vertex_shader="""
#version 330
in vec3 pos, normal, uv;
out vec3 p,n,coord;
uniform vec3 center;
uniform float tilt, scale, aspect;
void main(){
    p=pos;n=normal;coord=uv;
    vec3 q=pos-center;
    float c=cos(tilt),s=sin(tilt);
    gl_Position=vec4(q.x/scale,(q.y*c+q.z*s)*aspect/scale,(q.y*s-q.z*c)/110.,1.);
}
""",fragment_shader="""
#version 330
in vec3 p,n,coord;
out vec4 color;
uniform vec4 ball;
uniform int mode;
uniform vec3 target;
uniform float tilt;
void main(){
    vec3 N=normalize(n);
    vec3 V=vec3(0,-sin(tilt),cos(tilt));
    if(dot(N,V)<0.)N=-N;
    vec3 L=normalize(vec3(-.72,.14,1.));
    vec3 tint=vec3(1.,.699,.545);
    float gloss=.11,ao=1.;
    if(mode==1){tint=vec3(.13,.68,.68);gloss=.43;}
    if(mode==2){
        tint=mix(vec3(.65,.72,.80),vec3(.16,.98,.82),1.-smoothstep(4.,5.,length(p-target)));
    }
    if(mode==0){
        float d=length(p-ball.xyz)-ball.w;
        ao=1.-.62*exp(-max(d,0.)*2.1);
        vec2 local=coord.xy-target.xy;
        float dotmask=1.-smoothstep(.038,.067,length(fract(local/.8+.5)-.5));
        tint=mix(tint,vec3(.33,.145,.095),dotmask*.72);
    }
    float light=.48+.52*max(0.,dot(N,L));
    float spec=pow(max(0.,dot(N,normalize(L+V))),32.);
    color=vec4(ao*(light*tint+gloss*spec),1.);
}
""")
detail = ctx.simple_framebuffer((560, 480), components=3)
context = ctx.simple_framebuffer((304, 480), components=3)


def draw(p, f, uv, mode, n=None):
    program['mode'].value = mode
    if n is None:
        n = normals(p, f)
    vb = ctx.buffer(np.hstack([p, n, uv]).astype('f4').tobytes())
    ib = ctx.buffer(f.astype('i4').tobytes())
    vao = ctx.vertex_array(program, [(vb, '3f 3f 3f', 'pos', 'normal', 'uv')], ib)
    vao.render()
    vao.release()
    ib.release()
    vb.release()


def view(fb, center, tilt, scale):
    fb.use()
    fb.clear(.094, .135, .18, 1)
    program['center'].value = tuple(center)
    program['tilt'].value = tilt
    program['scale'].value = scale
    program['aspect'].value = fb.width/fb.height


def pixels(fb):
    return np.frombuffer(fb.read(components=3), np.uint8).reshape(fb.height, fb.width, 3)[::-1]


def label(x, y, message, size=.62, color=(222, 232, 239)):
    cv2.putText(canvas, message, (x,y), cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA)


a,b = np.mgrid[-np.pi/2:np.pi/2:49j, 0:2*np.pi:65j]
unit = np.stack([np.cos(a)*np.cos(b),np.sin(a),np.cos(a)*np.sin(b)], axis=-1).reshape(-1,3)
grid = np.arange(a.size).reshape(a.shape)[:-1,:-1].ravel()
sphere = (grid[:,None]+[0,1,66,0,66,65]).reshape(-1,3)
mint = (100, 226, 204)
movie = ff.write_frames(prefix+'.mp4', (1504,752), fps=30, quality=9)
movie.send(None)
for scene, name in enumerate(['Abdomen','Upper arm','Forearm']):
    center = read(3)
    count, tris, removed = read(3,'i4')
    untouched = np.delete(faces,read(removed,'i4'),axis=0)
    rest = read(count*3).reshape(-1,3)
    mesh = read(tris*3,'i4').reshape(-1,3)
    frames = read(120*(4+6*count)).reshape(120,-1)
    program['target'].value = tuple(center)
    view(context,(0,121,0),0,41)
    draw(body,faces,body,2)
    overview = pixels(context)
    N = normals(rest,mesh)
    N *= np.sign(N[:,2:3])
    shift = frames[:,4:].reshape(120,2,count,3)-rest
    def area_vectors(q):
        a,b,c = (q[...,idx,:] for idx in mesh.T)
        return np.cross(b-a,c-a)
    flips = (area_vectors(shift+rest)*area_vectors(rest)).sum(axis=-1) <= 0
    # RMS of neighboring face-normal changes relative to bind pose.
    edges = {}
    pairs = []
    for k, f in enumerate(mesh):
        for a0,b0 in zip(f,np.roll(f,1)):
            key = tuple(sorted((a0,b0)))
            if key in edges:
                pairs.append((edges[key],k))
            edges[key] = k
    a0,b0 = np.array(pairs).T
    def direction(q):
        v = area_vectors(q)
        return v/np.linalg.norm(v,axis=-1,keepdims=True).clip(1e-10)
    dn = direction(shift[34:78]+rest)-direction(rest)
    print(name, "normal variation", np.sqrt(np.mean((dn[:,:,a0]-dn[:,:,b0])**2,axis=(0,2,3))))
    print(name, "reversed relative to rest",flips.sum(axis=(0,2)))
    if flips.any():
        raise ValueError("Triangle normal reversed")
    height = (shift*N).sum(axis=-1)
    tangent = shift-height[:,:,:,None]*N
    slide = np.linalg.norm(tangent,axis=-1)
    print(name,'peak mm',height.max(axis=(0,2))*10,slide.max(axis=(0,2))*10,
          'release',abs(shift[-1]).max()*10)
    near = untouched[(np.abs(body[untouched].mean(axis=1)-center)<[15,15,7]).all(axis=1)]
    bn = normals(body,faces)
    for i, frame in enumerate(frames):
        canvas = np.full((752,1504,3),(14,21,30),np.uint8)
        label(24,44,'AVATELIER    /    SKIN CONTACT',.85)
        label(948,43,'0%d    %s'%(scene+1,name.upper()),.74,mint)
        label(1320,43,'%.2f s'%(i/30),.68)
        label(24,98,'Bind surface')
        canvas[120:600,24:328] = overview
        program['ball'].value = tuple(frame[:4])
        for side, p in enumerate(frame[4:].reshape(2,count,3)):
            left = 352+side*576
            view(detail,center+[0,0,.75],.92,6.1 if not scene else 4.05)
            draw(body,near,body,0,bn)
            draw(p,mesh,rest,0)
            draw(unit*frame[3]+frame[:3],sphere,unit,1,unit)
            canvas[120:600,left:left+560] = pixels(detail)
            label(left,98,['01    No preload','02    Skin prestrain  /  8%'][side],.68,mint if side else (205,213,222))
            label(left,641,'LIFT   %4.2f mm       SLIDE   %4.2f mm'%(
                10*height[i,side].max(),10*slide[i,side].max()),.65,mint)
        label(24,641,['PRESS','DRAG','HOLD','RELEASE'][int(i>=36)+int(i>=77)+int(i>=83)],.72,mint)
        label(24,712,'Dots follow skin material    /    Lift and slide show peak normal and tangential displacement across the patch.',.60)
        cv2.line(canvas,(24,674),(24+int(1455*i/119),674),mint,2)
        if i==34:
            cv2.imwrite(prefix+str(scene)+"-press.png",canvas[:,:,::-1])
        if i==63:
            cv2.imwrite(prefix+str(scene)+'.png',canvas[:,:,::-1])
        movie.send(canvas.tobytes())
movie.close()
src.close()




