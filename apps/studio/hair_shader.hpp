#pragma once
#include "graphics/HairShader.h"
#include "graphics/Shader.h"

// The stock mesh vertex stage applies Studio's head palette. HairDeck emits
// closed ribbons, so write depth instead of relying on transparent draw order.
namespace eve {
inline constexpr char studioHairFragment[] = R"glsl(#version 450
layout(location=0) in vec3 normal;
layout(location=1) in vec2 uv;
layout(location=2) in vec4 tint;
layout(location=3) in vec3 world;
layout(location=4) in vec3 eye;
layout(location=0) out vec4 color;
layout(set=0,binding=0,std140) uniform Frame {
    mat4 mvp, model;
    vec4 key, light, objectTint, camera, ambient;
} frame;
// EVEngine graphics::hair::bindDefaults slots 0..14, then pigment, head center and up.
layout(push_constant) uniform Externals { float data[32]; } u;

vec3 unitOr(vec3 v, vec3 fallback) {
    float d=dot(v,v);
    return d>1e-18 ? v*inversesqrt(d) : fallback;
}
float hash(float n) { float p=fract(n*.1031); p*=p+33.33; return fract(p*(p+p)); }
float fibers(float x) {
    float width=fwidth(x);
    float a=floor(x);
    float f=smoothstep(0.,1.,fract(x));
    return (mix(hash(a),hash(a+1.),f)-.5)*(1.-smoothstep(.24,1.0,width));
}
float lobe(vec3 T,vec3 N,vec3 H,float shift,float power) {
    float h=dot(unitOr(T+shift*N,T),H);
    return pow(max(0.,1.-h*h),power*.5);
}
void main() {
    // The mesh normal stream carries a smoothed, skinned fiber tangent.
    vec3 T=unitOr(normal,vec3(0,-1,0));
    vec3 center=vec3(u.data[18],u.data[19],u.data[20]);
    vec3 up=vec3(u.data[21],u.data[22],u.data[23]);
    vec3 radial=world-center;
    vec3 N=unitOr(radial-.40*dot(radial,up)*up,up);
    N=unitOr(N-T*dot(N,T)*.76,N);
    vec3 L=unitOr(frame.key.xyz,normalize(vec3(-.55,.8,.9)));
    vec3 V=unitOr(eye-world,N),H=unitOr(L+V,N);
    float v=clamp(uv.y,0.,1.);
    // Each card occupies a separate U interval. Attenuate detail smaller
    // than a pixel instead of aliasing it during rotation or zoom.
    float x=uv.x+.012*sin(7.*v+uv.x*2.)+.005*sin(15.*v);
    float broad=fibers(6.*x);
    float fine=fibers(18.*x+.28*broad);
    float grain=.42*broad+.44*fine+.30*fibers(44.*x);
    float root=mix(1.-u.data[14],1.,smoothstep(0.,.66,v));
    float nl=dot(N,L), nv=clamp(dot(N,V),0.,1.);
    float shadow=mix(1.,smoothstep(-u.data[13],1.-u.data[13],nl),u.data[12]);
    vec3 pigment=vec3(u.data[15],u.data[16],u.data[17]);
    vec3 albedo=pigment*(.85+.91*grain)*root;
    float tilt=grain*.15;
    float R=lobe(T,N,H,u.data[2]+tilt,u.data[0]);
    float TRT=lobe(T,N,H,u.data[3]+tilt,u.data[0]*.34);
    float TT=pow(max(dot(-L,V),0.),3.)*(1.-nv);
    vec3 radiance=clamp(frame.light.rgb,vec3(.35),vec3(2.));
    vec3 diffuse=albedo*(frame.ambient.rgb*.72+vec3(.13)+radiance*(.19+.61*max(nl,0.)));
    vec3 shine=R*u.data[9]*vec3(.055)+TRT*u.data[11]*sqrt(pigment)*.27;
    vec3 scatter=TT*u.data[10]*sqrt(pigment)+albedo*u.data[5]*pow(1.-nv,3.);
    color=vec4((diffuse+shine*radiance*u.data[1]*(.58+grain)*root)*shadow+scatter,1.);
}
)glsl";
}
