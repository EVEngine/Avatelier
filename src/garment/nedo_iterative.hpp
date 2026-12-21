#pragma once
// DAT equations follow Newton's division planes (The Newton Developers,
// Copyright 2025-2026, Apache-2.0), with coordinates expressed in mm.
// Incremental potential in SI units. The shared simulator stores positions in mm.
// Reference equations: zhojyu/nedo, release 2026-12-05, energy and solver modules.
static constexpr auto iterativeSource = R"glsl(
// Geometry tail: one history record (gradient, displacement in mm, log scale in m)
// and one inertial target per particle. No CPU transfers between iterations.
void forceAdd(int i,vec3 g){
    ivec3 q=ivec3(round(clamp(g,vec3(-4096.),vec3(4096.))*16384.));
    atomicAdd(p[i].delta.x,q.x);
    atomicAdd(p[i].delta.y,q.y);
    atomicAdd(p[i].delta.z,q.z);
}
vec3 contactDerivative(vec3 n,float distance,float radius,vec3 relative){
    float depth=max(0.,radius-distance);
    float load=1000.*.001*depth*depth/radius;
    vec3 slip=relative-dot(relative,n)*n;
    float t=min(1.,length(slip)/(.01*DT*1000.));
    return load*(FRICTION*t*(2.-t)*slip/max(1.e-8,length(slip))-n);
}
void membrane(int j){
    ivec3 f=ivec3(c[CF+j].ids.xyz);
    mat2 invDm=mat2(c[REST+j].ids.xy,c[REST+j].ids.zw);
    mat2x3 F=mat2x3(p[f.y].x.xyz-p[f.x].x.xyz,p[f.z].x.xyz-p[f.x].x.xyz)*invDm;
    vec3 n=cross(F[0],F[1]);
    float ratio=max(length(n),1.e-10);
    // A [mu/2 (F:F - 2 J) + bulk/2 (J-1)^2].
    float d=((MU+BULK)*(ratio-1.)-MU)/ratio;
    mat2x3 P=mat2x3(MU*F[0]+d*cross(F[1],n),MU*F[1]+d*cross(n,F[0]));
    mat2x3 G=P*transpose(invDm)*(c[REST+j].data.x*.001);
    forceAdd(f.x,-G[0]-G[1]);forceAdd(f.y,G[0]);forceAdd(f.z,G[1]);
}
void hingeForce(int j){
    ivec4 id=ivec4(c[j].ids);
    vec3 a=p[id.x].x.xyz,e=p[id.y].x.xyz-a,u=p[id.z].x.xyz-a,v=p[id.w].x.xyz-a;
    float L=length(e);if(L<1.e-6)return;
    e/=L;
    vec3 l=cross(e,u),r=cross(e,v);
    if(min(length(l),length(r))*L<1.)return;
    vec3 g2=-l/dot(l,l),g3=r/dot(r,r);
    vec3 g1=-(g2*dot(e,u)+g3*dot(e,v))/L;
    float angle=atan(dot(l,v),dot(l,r))-c[j].data.x;
    angle-=6.28318530718*round(angle/6.28318530718);
    float k=angle*c[j].data.w;
    forceAdd(id.x,-k*(g1+g2+g3));forceAdd(id.y,k*g1);
    forceAdd(id.z,k*g2);forceAdd(id.w,k*g3);
}
void indexIteration(int i,bool swept){
    ivec3 f=ivec3(c[CF+i].ids.xyz);
    vec3 lo=vec3(1.e20),hi=-lo;
    bool moving=false;
    for(int k=0;k<3;k++){
        vec3 a=p[f[k]].x.xyz,b=a+(swept?p[f[k]].anchor.xyz:vec3(0));
        moving=moving||any(notEqual(a,b));
        lo=min(lo,min(a,b));hi=max(hi,max(a,b));
    }
    c[CF+i].data.w=moving?1.:0.;
    float pad=swept?.005:2.5;
    c[CF+i].data.xyz=lo-pad;c[CF+i].aux.xyz=hi+pad;
    insertBox(i,lo-pad,hi+pad,true);
}
// Positive float bits have the same ordering as signed integers on [0,1].
void clipPlane(int i,float gap,float speed){
    if(speed<0.&&gap+speed<0.)
        atomicMin(p[i].delta.w,floatBitsToInt(clamp(.85*gap/(-speed),0.,1.)));
}
// All coordinates relative to the first positive vertex. Certify both
// orientations against every endpoint, including near-coplanar features.
void testAxis(vec3 axis,vec3 b,vec3 c0,vec3 d,bool edge,
              inout vec3 n,inout float low,inout float high){
    float len=length(axis);
    if(len<1.e-9)return;
    axis/=len;
    vec3 q=vec3(dot(axis,b),dot(axis,c0),dot(axis,d));
    float amin=edge?min(0.,q.x):0.,amax=edge?max(0.,q.x):0.;
    float bmin=min(q.y,q.z),bmax=max(q.y,q.z);
    if(!edge){bmin=min(bmin,q.x);bmax=max(bmax,q.x);}
    if(amin-bmax>low-high){low=amin;high=bmax;n=axis;}
    if(bmin-amax>low-high){low=-amax;high=-bmin;n=-axis;}
}
vec3 toSegment(vec3 q,vec3 e){
    return q-e*clamp(dot(q,e)/max(1.e-18,dot(e,e)),0.,1.);
}
void primitive(ivec4 ids,vec4 weights,vec3 diff,bool edge,bool swept){
    float len=length(diff);
    if(!swept&&len<1.e-6)return;
    vec3 n=diff/max(len,1.e-12);
    if(!swept){
        float radius=((ids.x<OUTER_COUNT)!=(ids.z<OUTER_COUNT))?5.:shell;
        if(len>=radius)return;
        vec3 rel=diff;
        for(int k=0;k<4;k++)rel-=weights[k]*p[ids[k]].old.xyz;
        vec3 g=contactDerivative(n,len,radius,rel);
        for(int k=0;k<4;k++)forceAdd(ids[k],weights[k]*g);
        return;
    }
    // At the closest points of two convex primitives a division plane separates
    // all endpoints. Clip the whole linear sweep, not just the end positions.
    vec3 origin=p[ids.x].x.xyz;
    vec3 b=p[ids.y].x.xyz-origin,c0=p[ids.z].x.xyz-origin,d=p[ids.w].x.xyz-origin;
    float low=0.,high=0.;
    testAxis(diff,b,c0,d,edge,n,low,high);
    if(low-high<.002){
        vec3 e=d-c0;
        if(edge){
            testAxis(cross(b,e),b,c0,d,true,n,low,high);
            testAxis(toSegment(-c0,e),b,c0,d,true,n,low,high);
            testAxis(toSegment(b-c0,e),b,c0,d,true,n,low,high);
            testAxis(toSegment(c0,b),b,c0,d,true,n,low,high);
            testAxis(toSegment(d,b),b,c0,d,true,n,low,high);
            testAxis(cross(b,cross(diff,b)),b,c0,d,true,n,low,high);
            testAxis(cross(e,cross(diff,e)),b,c0,d,true,n,low,high);
        }else{
            vec3 face=cross(c0-b,d-b);
            testAxis(face,b,c0,d,false,n,low,high);
            testAxis(cross(face,c0-b),b,c0,d,false,n,low,high);
            testAxis(cross(face,d-b),b,c0,d,false,n,low,high);
            testAxis(cross(face,e),b,c0,d,false,n,low,high);
        }
    }
    if(low<=high)return;
    float va=0.,vb=0.;
    for(int k=0;k<4;k++){
        float speed=dot(n,p[ids[k]].anchor.xyz);
        if(k==0||(edge&&k==1))va=max(va,-speed);else vb=max(vb,speed);
    }
    float clearance=low-high;
    if(va+vb<clearance-.002)return;
    float margin=clamp(.001/clearance,.05,.5);
    float ratio=va+vb>0.?clamp(vb/(va+vb),margin,1.-margin):.5;
    float plane=high+ratio*clearance;
    for(int k=0;k<4;k++){
        int i=ids[k];
        float side=(k==0||(edge&&k==1))?1.:-1.;
        clipPlane(i,side*(dot(n,p[i].x.xyz-origin)-plane)-.001,side*dot(n,p[i].anchor.xyz));
    }
}
void vertexIteration(int i,ivec3 f,bool swept){
    vec3 q=p[i].x.xyz,a=p[f.x].x.xyz,b=p[f.y].x.xyz,d=p[f.z].x.xyz;
    vec3 w=bary(q,a,b,d);
    primitive(ivec4(i,f),vec4(1.,-w),q-(w.x*a+w.y*b+w.z*d),false,swept);
}
void iterationPair(ivec3 f,ivec3 g,int mf,int mg,bool swept){
    for(int k=0;k<3;k++){
        if((mf&(1<<k))!=0)vertexIteration(f[k],g,swept);
        if((mg&(1<<k))!=0)vertexIteration(g[k],f,swept);
        if((mf&(8<<k))==0)continue;
        for(int j=0;j<3;j++){
            if((mg&(8<<j))==0)continue;
            ivec4 id=ivec4(f[k],f[(k+1)%3],g[j],g[(j+1)%3]);
            vec3 u=p[id.y].x.xyz-p[id.x].x.xyz,v=p[id.w].x.xyz-p[id.z].x.xyz,w=p[id.x].x.xyz-p[id.z].x.xyz;
            float a=dot(u,u),b=dot(u,v),r=dot(v,v),d=dot(u,w),e=dot(v,w),det=a*r-b*b;
            if(min(a,r)<1.e-10)continue;
            float s=det>1.e-8?clamp((b*e-r*d)/det,0.,1.):0.;
            float t=clamp((b*s+e)/r,0.,1.);
            s=clamp((b*t-d)/a,0.,1.);
            primitive(id,vec4(1.-s,s,t-1.,-t),w+s*u-t*v,true,swept);
        }
    }
}
void prepareStep(int i){
    if(tick==0&&pose[0].w>0.){
        c[HIST+i].ids=vec4(0);c[HIST+i].data=vec4(0);
        c[HIST+i].aux=vec4(log(.0001));
        c[INERT+i].aux=vec4(0);
    }
    c[INERT+i].ids.xyz=p[i].old.xyz+DT*p[i].v.xyz;
    vec3 oldVelocity=c[INERT+i].aux.xyz;
    vec3 v=p[i].v.xyz+vec3(0,9810.*DT,0);
    vec3 start=p[i].x.xyz-p[i].old.xyz;
    if(p[i].x.w>0.)start.y+=9810.*DT*DT-clamp((oldVelocity.y-v.y)*DT,0.,9810.*DT*DT);
    c[INERT+i].aux.xyz=v;
    p[i].x.xyz=p[i].old.xyz;
    p[i].anchor.xyz=start;
    p[i].delta=ivec4(0,0,0,floatBitsToInt(1.));
    clipPlane(i,p[i].plane.w+skinGap(i),dot(p[i].plane.xyz,start));
}
void initializeCandidate(int i){
    p[i].x.xyz+=intBitsToFloat(p[i].delta.w)*p[i].anchor.xyz;
    p[i].delta=ivec4(0);
    p[i].grad.xyz=vec3(0);
}
void potential(int i){
    vec3 x=p[i].x.xyz,move;
    vec4 plane=nearest(x,move);
    c[INERT+i].data=plane;
    vec3 g=vec3(p[i].delta.xyz)/16384.;
    if(p[i].x.w>0.){
        // The inertial prediction already contains gravity and aerodynamic force.
        g+=(x-c[INERT+i].ids.xyz)*(.001/(DT*DT*p[i].x.w));
        g+=contactDerivative(plane.xyz,plane.w,skinGap(i),x-p[i].old.xyz-move);
        if(ANCHOR>0.&&p[i].old.w>0.)g+=.001*ANCHOR*(x-target(i));
        if(SEWING!=0){
            vec4 seam=c[ADJ+i].data;
            float age=assemblyFrame()-seam.y*120.-seam.z*32.;
            for(int k=0;k<2;k++){
                int a=int(k==0?seam.x:seam.w)-1;
                if(a<0)continue;
                float slack=k==0?(i<OUTER_COUNT?612.:460.)*(1.-smoothstep(0.,82.,age)):
                    c[ADJ+i].aux.x*(1.-smoothstep(0.,68.,assemblyFrame()));
                vec3 d=x-p[a].x.xyz;
                g+=d*max(0.,1.-slack/max(1.e-8,length(d)));
            }
        }
    }else g=vec3(0);
    p[i].grad.xyz=g;
    p[i].delta=ivec4(0);
}
void historyInput(int lane){
    float sum=0.;
    for(int i=lane;i<N;i+=128)sum+=dot(p[i].grad.xyz,p[i].grad.xyz);
    float rms=max(1.e-20,sqrt(reduceSum(sum)/(3.*FREE_COUNT)));
    for(int i=lane;i<N;i+=128){
        vec3 a=p[i].grad.xyz/rms,b=c[HIST+i].ids.xyz/rms;
        vec3 d=.001*c[HIST+i].data.xyz/exp(c[HIST+i].aux.xyz);
        for(int k=0;k<3;k++){
            features[9*i+k]=10.*tanh(.1*a[k]);
            features[9*i+3+k]=10.*tanh(.1*b[k]);
            features[9*i+6+k]=10.*tanh(.1*d[k]);
        }
    }
}
void proposeIteration(int i){
    vec3 s=c[HIST+i].aux.xyz;
    vec3 dx=vec3(0);
    for(int k=0;k<3;k++){
        s[k]=max(-20.,s[k]+2.*tanh(.5*scaleOut[k])-1.);
        dx[k]=1000.*exp(s[k])*tanh(direction[3*i+k]);
    }
    c[HIST+i].aux.xyz=min(s,vec3(log(.0085)));
    if(p[i].x.w==0.)dx=vec3(0);
    if(any(isnan(dx))||any(isinf(dx))){atomicOr(errors,32);dx=vec3(0);}
    p[i].anchor.xyz=dx*min(1.,8.5/max(1.e-9,length(dx)));
    p[i].delta.w=floatBitsToInt(1.);
    vec4 plane=c[INERT+i].data;
    clipPlane(i,plane.w,dot(plane.xyz,p[i].anchor.xyz));
}
void acceptIteration(int i){
    float t=intBitsToFloat(p[i].delta.w);
    vec3 before=p[i].x.xyz;
    p[i].x.xyz+=t*p[i].anchor.xyz;
    c[HIST+i].ids.xyz=p[i].grad.xyz;
    c[HIST+i].data.xyz=p[i].x.xyz-before;
    // The tangent plane has been consumed. Save the safe iterate across sewing.
    c[INERT+i].data.xyz=p[i].x.xyz;
    p[i].grad.xyz=vec3(0);
    p[i].delta=ivec4(0);
    if(t<1.)atomicAdd(hits[H_CAP+OUTER_COUNT].ids.w,1);
}
void stageCorrection(int i){
    vec3 base=c[INERT+i].data.xyz;
    vec3 move;
    // Include the terminal skin projection in the swept displacement.
    if(p[i].x.w>0.){
        vec4 skin=nearest(p[i].x.xyz,move);
        p[i].x.xyz+=skin.xyz*max(0.,skinGap(i)-skin.w);
    }
    vec4 plane=nearest(base,move);
    p[i].anchor.xyz=p[i].x.xyz-base;
    p[i].x.xyz=base;
    p[i].delta=ivec4(0,0,0,floatBitsToInt(1.));
    clipPlane(i,max(0.,plane.w),dot(plane.xyz,p[i].anchor.xyz));
}
void commitCorrection(int i){
    float t=intBitsToFloat(p[i].delta.w);
    vec3 update=t*p[i].anchor.xyz;
    p[i].x.xyz+=update;
    c[HIST+i].data.xyz+=update;
    // Split positional stabilization from momentum after guide release.
    // The final skin push is handled separately by finishVertex.
    float release=smoothstep(270.,340.,assemblyFrame());
    p[i].grad.xyz=mix(p[i].grad.xyz*t,update,release);
    p[i].delta=ivec4(0);
    if(t<1.)atomicAdd(hits[H_CAP+OUTER_COUNT].ids.w,1);
}
// Joint mass-metric projection. Endpoints read immutable geometry and
// evaluate the same canonical pair, including both skin and layer planes.
vec3 projectContact(vec3 y,vec3 origin,vec4 plane,float margin){
    return y+plane.xyz*max(0.,margin-plane.w-dot(plane.xyz,y-origin));
}
vec3 solveThreadPair(bool first,int i,int j,float slack,vec4 si,vec4 sj,vec4 li,vec4 lj){
    vec3 x=p[i].x.xyz,y=p[j].x.xyz;
    float a=p[i].x.w,b=p[j].x.w;
    vec3 u=x,v=y;
    // Alternating proximal projections of the thread ball and unilateral
    // halfspaces. When slack is zero, move the common point as a unit.
    for(int k=0;k<4;k++){
        vec3 d=v-u;
        vec3 step0=d*(max(0.,1.-slack/max(length(d),1.e-8))/(a+b));
        u+=a*step0;v-=b*step0;
        if(a>0.){
            u=projectContact(u,x,si,skinGap(i));
            u=projectContact(u,x,li,2.5);
        }
        if(slack==0.&&a*b>0.)v=u;
        if(b>0.){
            v=projectContact(v,y,sj,skinGap(j));
            v=projectContact(v,y,lj,2.5);
        }
        if(slack==0.&&a*b>0.)u=v;
    }
    return first?u:v;
}
void threadProposal(int i){
    vec4 seam=c[ADJ+i].data;
    vec3 x=p[i].x.xyz,dx=vec3(0),move;
    vec4 overlay=layerPlane(i);
    vec4 skin=vec4(0,0,0,1000);
    bool stitched=seam.x>0.||seam.w>0.;
    if(stitched||overlay.w<2.5)skin=nearest(x,move);
    for(int k=0;k<2;k++){
        int j=int(k==0?seam.x:seam.w)-1;
        if(j<0||p[i].x.w<=0.)continue;
        float age=assemblyFrame()-seam.y*120.-seam.z*32.;
        float slack=k==0?(i<OUTER_COUNT?612.:460.)*(1.-smoothstep(0.,82.,age)):
            c[ADJ+i].aux.x*(1.-smoothstep(0.,68.,assemblyFrame()));
        vec4 other=nearest(p[j].x.xyz,move),layer=layerPlane(j);
        vec3 targetPos=i<j?solveThreadPair(true,i,j,slack,skin,other,overlay,layer):
            solveThreadPair(false,j,i,slack,other,skin,layer,overlay);
        dx+=targetPos-x;
    }
    if(seam.x>0.&&seam.w>0.)dx*=.5;
    dx+=overlay.xyz*clamp(2.5-overlay.w-dot(overlay.xyz,dx),0.,6.);
    p[i].anchor.xyz=dx;
    p[i].delta=ivec4(0,0,0,floatBitsToInt(1.));
    clipPlane(i,skin.w,dot(skin.xyz,dx));
    clipPlane(i,overlay.w-2.5,dot(overlay.xyz,dx));
}
void applyThread(int i){
    float t=intBitsToFloat(p[i].delta.w);
    vec3 d=t*p[i].anchor.xyz;
    p[i].x.xyz+=d;
    c[HIST+i].data.xyz+=d;
    p[i].grad.xyz+=d*smoothstep(270.,340.,assemblyFrame());
    p[i].delta=ivec4(0);
    if(t<1.)atomicAdd(hits[H_CAP+OUTER_COUNT].ids.w,1);
}
// One invocation owns the entire live component. Expanded particle slots
// are scatter copies for the panel stencils, neural graph and UV splits.
void reduceWeld(int id,int op){
    vec4 span=c[WELD+id].ids;
    float frame=assemblyFrame();
    if(frame<span.z||frame>=span.w)return;
    int first=WMEM+int(span.x),end=WMEM+int(span.y);
    vec3 x=vec3(0),v=vec3(0),history=vec3(0);
    int fraction=floatBitsToInt(1.);
    for(int j=first;j<end;j++){
        int i=int(c[j].ids.x);
        float w=c[j].ids.y;
        if(op==0||op==4){
            x+=w*p[i].x.xyz;
            v+=w*p[i].v.xyz;
            if(op==4)history+=w*(c[HIST+i].data.xyz-p[i].x.xyz);
        }else if(op==1){
            x+=p[i].grad.xyz;
            v+=w*c[HIST+i].ids.xyz;
            history+=w*c[HIST+i].data.xyz;
        }else if(op==2)x+=w*p[i].anchor.xyz;
        if(op==2||op==3)fraction=min(fraction,p[i].delta.w);
    }
    // Reduce the physical gradient by summation, then broadcast its mean
    // to preserve the checkpoint's per-panel feature scale.
    if(op==1)x/=float(end-first);
    for(int j=first;j<end;j++){
        int i=int(c[j].ids.x);
        if(op==0||op==4){
            p[i].x.xyz=x;p[i].v.xyz=v;
            if(op==4)c[HIST+i].data.xyz=history+x;
        }else if(op==1){
            p[i].grad.xyz=x;
            c[HIST+i].ids.xyz=v;
            c[HIST+i].data.xyz=history;
        }else{
            if(op==2)p[i].anchor.xyz=x;
            p[i].delta.w=fraction;
        }
    }
}
// Limit inertial carry after release to the same trust radius as a
// network step. Keep contact and thread displacements in the accepted state.
void limitCarry(int i){
    if(assemblyFrame()<270.)return;
    float travel=length(p[i].v.xyz)*DT;
    p[i].v.xyz*=min(1.,8.5/max(1.e-8,travel));
}
)glsl";
