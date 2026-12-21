"""Render avatelier_tissue binary output. Requires numpy, moderngl, opencv-python, imageio-ffmpeg."""
import sys
import cv2
import numpy as np
import moderngl as gl
import imageio_ffmpeg as ff

ctx = gl.create_standalone_context()
size = 480
fb = ctx.simple_framebuffer((size, size), components=3)
fb.use()
ctx.enable(gl.DEPTH_TEST)
program = ctx.program(vertex_shader="""
#version 330
in vec3 pos, normal;
out vec3 p,n;
uniform float angle,zoom;
void main(){
    p=pos;n=normal;
    float c=cos(angle),s=sin(angle);
    gl_Position=vec4(pos.x/zoom,(pos.y*c-pos.z*s)/zoom,-(pos.y*s+pos.z*c)/30.,1.);
}
""", fragment_shader="""
#version 330
in vec3 p,n;
out vec4 color;
uniform vec3 tint;
uniform vec4 segment;
uniform float radius;
uniform int mode;
void main(){
    vec3 N=normalize(n);
    vec3 L=normalize(vec3(-.48,.86,.45));
    float ao=1.;
    if(mode==0){
        vec2 d=segment.zw-segment.xy;
        vec2 a=p.xy-segment.xy;
        float t=clamp(dot(a,d)/max(dot(d,d),.001),0.,1.);
        float gap=length(vec3(a-t*d,p.z))-radius;
        ao=1.-.59*exp(-max(gap,0.)*1.65);
    }
    if(mode==2)ao=1.-.65*exp(-abs(p.y)*2.);
    float diffuse=.53+.47*max(dot(N,L),0.);
    float spec=pow(max(dot(N,normalize(L+vec3(0,.23,1))),0.),22.);
    color=vec4(ao*(tint*diffuse+vec3(.16)*spec),1.);
}
""")
grid = np.arange(49*49).reshape(49,49)[:-1,:-1].ravel()
idx = ctx.buffer((grid[:,None]+[0,49,50,0,50,1]).astype('i4').tobytes())
buf = ctx.buffer(reserve=49*49*24)
vao = ctx.vertex_array(program, [(buf,'3f 3f','pos','normal')], idx)


def draw(p, n, tint, mode):
    program['mode'].value = mode
    program['tint'].value = tint
    buf.write(np.concatenate((p,n),axis=-1).astype('f4').tobytes())
    vao.render()


def render(scene, data):
    fb.clear(.095,.128,.17,1)
    x,y,u,v,r,angle = data[:6]
    program['segment'].value = (x,y,u,v)
    program['radius'].value = r
    program['angle'].value = [.37,.29,.09][scene]
    program['zoom'].value = [5.6,4.6,5.6][scene]
    for side, p in enumerate(data[6:].reshape(-1,49,49,3)):
        if scene==2:
            p = p.copy()
            sign = 1 if side else -1
            c,h = np.cos(angle),sign*np.sin(angle)
            x0,y0 = p[:,:,0]+7,p[:,:,1]-.65*sign
            p[:,:,0],p[:,:,1] = c*x0-h*y0-7,h*x0+c*y0
        dz,dx = np.gradient(p, axis=(0,1))
        n = np.cross(dz,dx)*(-1 if side else 1)
        n /= np.linalg.norm(n,axis=-1,keepdims=True).clip(1e-8)
        draw(p,n,(1,.69,.53) if not side else (.97,.61,.46),2 if scene==2 else 0)
    if scene!=2:
        a,b = np.mgrid[-np.pi/2:np.pi/2:49j,0:2*np.pi:49j]
        axis = np.array([u-x,v-y,0])
        w = axis/max(np.linalg.norm(axis),1e-8) if scene else np.array([0,1,0])
        n = (np.sin(a)[...,None]*w + (np.cos(a)*np.cos(b))[...,None]*[w[1],-w[0],0]
             + (np.cos(a)*np.sin(b))[...,None]*[0,0,1])
        draw([x,y,0]+r*n+(a>0)[...,None]*axis,n,(.33,.77,.8) if not scene else (1,.79,.63),1)
    return np.frombuffer(fb.read(components=3),np.uint8).reshape(size,size,3)[::-1]


def label(x,y,msg,scale=.58,color=(222,229,240)):
    cv2.putText(canvas,msg,(x,y),cv2.FONT_HERSHEY_SIMPLEX,scale,color,1,cv2.LINE_AA)


with open(sys.argv[1],'rb') as src:
    clips = [np.fromfile(src,'f4',120*k).reshape(120,k)
             for k in (7209,7209,14412)]
movie = ff.write_frames(sys.argv[2]+'.mp4',(1504,784),fps=30,quality=9,macro_block_size=1)
movie.send(None)
for frame in range(120):
    canvas = np.full((784,1504,3),(16,23,33),np.uint8)
    label(24,45,'AVATELIER    /    SOFT TISSUE                                    XPBD     +     TWO LAYERS',.78)
    label(1350,45,'%4.2f s'%(frame/30),.72,(108,225,208))
    for i,name in enumerate(['01   Sphere press','02   Fingertip slide','03   Elbow flexion']):
        left = 16+496*i
        label(left+8,94,name,.7)
        data = clips[i][frame]
        canvas[114:594,left:left+480] = render(i,data)
        dy = data[7:7209:3]-clips[i][0,7:7209:3]
        # Displacement in local coordinates, excluding the rigid pose.
        profile = dy.reshape(49,49)[24]
        cv2.line(canvas,(left+22,681),(left+458,681),(84,99,116),1)
        points = np.stack((np.linspace(left+22,left+458,49),681-56*profile),axis=1)
        cv2.polylines(canvas,[points.round().astype(np.int32)],False,(108,225,208),2,cv2.LINE_AA)
        label(left+8,638,'DENT  %5.2f mm       BULGE  %4.2f mm'%(
            max(0,-10*dy.min()),max(0,10*dy.max())),.57,(108,225,208))
    label(24,768,"CENTERLINE    /    Vertical displacement relative to resting skin    (5.6 px/mm)",.47,(152,166,184))
    movie.send(canvas.tobytes())
    if frame==54:
        cv2.imwrite(sys.argv[2]+'.png',canvas[:,:,::-1])
movie.close()

