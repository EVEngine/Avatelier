#pragma once
// All lengths are millimetres. One command buffer covers every substep of a frame.
static constexpr auto clothSource = R"glsl(
layout(local_size_x=128) in;
layout(push_constant) uniform Params { int tick, start, count, iter; };
struct Particle {
    vec4 x, old, v, plane, motion, anchor, grad;
    ivec4 delta;
};
struct Constraint { vec4 ids, data, aux; };
struct Contact { ivec4 ids; vec4 w, plane; };
layout(binding=0) buffer Particles { Particle p[]; };
layout(binding=1) buffer Constraints { Constraint c[]; };
layout(binding=2) readonly buffer Poses { vec4 pose[]; };
layout(binding=3) buffer Grid {
    int errors, pushes, bodyPushes, pairs, bodyNodes, clothNodes, compactSize, unused1;
    int contactLoad[((NB+3)/4+1)*4];
    int head[131072];
    int bucketSize[65536];
    int compact[B_CAP];
    vec4 bounds[4*GROUPS];
    ivec4 nodes[];
};
layout(binding=4) buffer Contacts { Contact hits[]; };
layout(binding=5) buffer Features { float features[]; };
layout(binding=6) readonly buffer Direction { float direction[]; };
layout(binding=7) readonly buffer Scale { float scaleOut[]; };
const float shell=3.5;
float timeFraction(){ return float(tick+1)/float(STEPS); }
vec3 body(int j){return mix(pose[4*j].xyz,pose[4*j+2].xyz,timeFraction());}
vec3 target(int i){return mix(pose[4*NB+2*i].xyz,pose[4*NB+2*i+1].xyz,timeFraction());}
int hashCell(ivec3 cell){
    uvec3 v=uvec3(cell)*uvec3(73856093u,19349663u,83492791u);
    return int((v.x^v.y^v.z)&65535u);
}
ivec3 cell(vec3 pos){return ivec3(floor(pos/40.));}
int bodyKey(ivec3 pos){return (pos.x&31) | ((pos.z&31)<<5) | ((pos.y&63)<<10);}
void insertBox(int i,vec3 lo,vec3 hi,bool cloth){
    ivec3 l=cell(lo),h=cell(hi);
    if(any(greaterThan(h-l,ivec3(20)))){atomicOr(errors,1);return;}
    int size=(h.x-l.x+1)*(h.y-l.y+1)*(h.z-l.z+1);
    int at=cloth?atomicAdd(clothNodes,size):atomicAdd(bodyNodes,size);
    if(at+size>(cloth?C_CAP:B_CAP)){atomicOr(errors,2);return;}
    if(cloth)at+=B_CAP;
    else c[BF+i].aux.xy=vec2(at,size);
    for(int x=l.x;x<=h.x;x++)for(int y=l.y;y<=h.y;y++)for(int z=l.z;z<=h.z;z++){
        int key=cloth ? hashCell(ivec3(x,y,z))+65536 : bodyKey(ivec3(x,y,z));
        if(cloth){
            int next=atomicExchange(head[key],at);
            nodes[at++]=ivec4(i,next,x,y);
        }else{
            int slot=atomicAdd(bucketSize[key],1);
            nodes[at++]=ivec4(i,key,slot,0);
        }
    }
}
// Small cells permit a collision-free key over the local body volume.
// Modulo aliases only add candidates, which nearest rejects by exact bounds.

void reserveBucket(int i){
    if(bucketSize[i]>0)head[i]=atomicAdd(compactSize,bucketSize[i]);
}
void scatterBody(int i){
    ivec2 range=ivec2(c[BF+i].aux.xy);
    for(int j=0;j<range.y;j++){
        ivec4 node=nodes[range.x+j];
        compact[head[node.y]+node.z]=i;
    }
}
void indexBody(int i){
    c[BF+i].aux.xy=vec2(0);
    // Consecutive faces in the character mesh are usually neighbours.
    // Linear interpolation of endpoint boxes encloses all linearly animated vertices.
    for(int j=0;j<2;j++){
        vec3 l=vec3(1e8),h=-l;
        for(int t=BODY_GROUP_SIZE*i;t<min(BODY_GROUP_SIZE*(i+1),BODY_FACES);t++){
            ivec3 f=ivec3(c[BF+t].ids.xyz);
            for(int k=0;k<3;k++){
                vec3 a=pose[4*f[k]+2*j].xyz;
                l=min(l,a);h=max(h,a);
            }
        }
        bounds[4*i+2*j]=vec4(l,0);
        bounds[4*i+2*j+1]=vec4(h,0);
    }
    insertBox(i,min(bounds[4*i].xyz,bounds[4*i+2].xyz)-20.,
                max(bounds[4*i+1].xyz,bounds[4*i+3].xyz)+20.,false);
}
vec3 bary(vec3 q,vec3 a,vec3 b,vec3 d){
    vec3 u=b-a,v=d-a,w=q-a;
    float uu=dot(u,u),uv=dot(u,v),vv=dot(v,v);
    float det=uu*vv-uv*uv;
    float s=(dot(w,u)*vv-dot(w,v)*uv)/max(1e-12,det);
    float t=(dot(w,v)*uu-dot(w,u)*uv)/max(1e-12,det);
    if(det>1e-10 && min(s,t)>=0. && s+t<=1.)return vec3(1.-s-t,s,t);
    vec3 pts[3]=vec3[3](a,b,d);
    float best=1e30;vec3 weights=vec3(0);
    for(int j=0;j<3;j++){
        int k=(j+1)%3;
        vec3 e=pts[k]-pts[j];
        float r=clamp(dot(q-pts[j],e)/max(dot(e,e),1e-12),0.,1.);
        vec3 delta=q-pts[j]-r*e;
        float ds=dot(delta,delta);
        if(ds<best){best=ds;weights=vec3(0);weights[j]=1.-r;weights[k]=r;}
    }
    return weights;
}
// Return local signed distance and barycentric surface motion.
vec4 closestBody(vec3 q,out vec3 move,bool feedback){
    float best=400.;vec3 diff=vec3(0),weights=vec3(0);
    ivec3 f=ivec3(-1);move=vec3(0);
    if(NB==0)return vec4(0,0,0,1000);
    int key=bodyKey(cell(q)), first=head[key];
    for(int j=0;j<bucketSize[key];j++){
        int group=compact[first+j];
        int base=4*group;
        vec3 lo=mix(bounds[base].xyz,bounds[base+2].xyz,timeFraction());
        vec3 hi=mix(bounds[base+1].xyz,bounds[base+3].xyz,timeFraction());
        vec3 gap=q-clamp(q,lo,hi);
        if(dot(gap,gap)>=best)continue;
        for(int t=BODY_GROUP_SIZE*group;t<min(BODY_GROUP_SIZE*(group+1),BODY_FACES);t++){
            ivec3 ids=ivec3(c[BF+t].ids.xyz);
            vec3 a=body(ids.x),b=body(ids.y),d=body(ids.z);
            vec3 bound=q-clamp(q,min(a,min(b,d)),max(a,max(b,d)));
            if(dot(bound,bound)>=best)continue;
            vec3 w=bary(q,a,b,d);
            vec3 delta=q-(a*w.x+b*w.y+d*w.z);
            float ds=dot(delta,delta);
            if(ds<best){best=ds;f=ids;weights=w;diff=delta;}
        }
    }
    if(f.x<0)return vec4(0,0,0,1000);
    // Keep the strongest nearby compression per vertex, not the number of solver iterations.
    if(feedback && best<(CLEARANCE+1.)*(CLEARANCE+1.)){
        float compression=clamp(CLEARANCE+1.-sqrt(best),0.,3.5);
        for(int k=0;k<3;k++)atomicMax(contactLoad[f[k]],int(1024.*compression*weights[k]));
    }
    vec3 n=vec3(0);
    for(int k=0;k<3;k++){
        int a=4*f[k];
        n+=weights[k]*mix(pose[a+1].xyz,pose[a+3].xyz,timeFraction());
        move+=weights[k]*(pose[a+2].xyz-pose[a].xyz)/float(STEPS);
    }
    n/=max(length(n),1e-10);
    return vec4(n,(dot(diff,n)<0.?-1.:1.)*sqrt(best));
}
vec4 nearest(vec3 q,out vec3 move){return closestBody(q,move,false);}
void indexCloth(int i){
    ivec3 f=ivec3(c[CF+i].ids.xyz);
    vec3 a=p[f.x].old.xyz,b=p[f.y].old.xyz,d=p[f.z].old.xyz;
    vec3 l=min(a,min(b,d))-shell,h=max(a,max(b,d))+shell;
    if(OUTER_COUNT>0)for(int k=0;k<3;k++){
        l=min(l,p[f[k]].x.xyz-shell);
        h=max(h,p[f[k]].x.xyz+shell);
    }
    c[CF+i].data.xyz=l;c[CF+i].aux.xyz=h;
    insertBox(i,l,h,true);
}
void emitHit(ivec4 ids,vec4 w,vec3 d){
    float ds=dot(d,d);
    if(ds>=49.||ds<1e-12)return;
    float eff=0.;
    for(int k=0;k<4;k++)eff+=p[ids[k]].x.w*w[k]*w[k];
    if(eff<1e-10)return;
    int j=atomicAdd(pairs,1);
    if(j>=H_CAP){atomicOr(errors,4);return;}
    hits[j]=Contact(ids,w,vec4(d*inversesqrt(ds),eff));
}
// Bracket a moving vertex/face crossing using the signed tetrahedral volume.
vec3 atTime(int i,float t){return mix(p[i].old.xyz,p[i].x.xyz,t);}
void sweepFace(int i,ivec3 g,int face,vec3 w,vec3 u,vec3 v,float side,bool interior){
    float before=side*dot(w,cross(u,v));
    vec3 a=p[g.x].x.xyz;
    float after=side*dot(p[i].x.xyz-a,cross(p[g.y].x.xyz-a,p[g.z].x.xyz-a));
    if(before>=0. && after<0.){
        float lo=0.,hi=1.;
        for(int j=0;j<8;j++){
            float t=(lo+hi)*.5;
            vec3 b=atTime(g.x,t);
            vec3 n=cross(atTime(g.y,t)-b,atTime(g.z,t)-b);
            if(side*dot(atTime(i,t)-b,n)>=0.)lo=t;else hi=t;
        }
        vec3 b=atTime(g.x,hi),e=atTime(g.y,hi)-b,h=atTime(g.z,hi)-b;
        vec3 n=cross(e,h),q=atTime(i,hi)-b;
        float det=dot(n,n),s=dot(cross(q,h),n),t=dot(cross(e,q),n);
        if(det>1e-8&&min(s,t)>=0.&&s+t<=det){
            emitHit(ivec4(i,g),vec4(1.,(s+t)/det-1.,-s/det,-t/det),side*normalize(n));
            atomicAdd(hits[H_CAP+OUTER_COUNT].ids.x,1);
            if(side>0.)atomicMin(hits[H_CAP+i].ids.x,face);
            return;
        }
    }
    if(side>0.&&interior){
        float gap=abs(before)*inversesqrt(max(1.e-10,dot(cross(u,v),cross(u,v))));
        if(gap<7.)atomicMin(hits[H_CAP+i].ids.x,(1+int(gap*32.))*CF_COUNT+face);
    }
}
// Detect transverse edge crossings, retaining both segment parameters at impact.
bool sweepEdges(ivec4 id,vec3 u,vec3 v,vec3 w){
    vec3 a=p[id.x].x.xyz,b=p[id.z].x.xyz;
    float startSide=dot(w,cross(u,v));
    float endSide=dot(a-b,cross(p[id.y].x.xyz-a,p[id.w].x.xyz-b));
    if(startSide*endSide>=0.)return false;
    float lo=0.,hi=1.;
    for(int j=0;j<8;j++){
        float t=(lo+hi)*.5;
        a=atTime(id.x,t);b=atTime(id.z,t);
        vec3 n=cross(atTime(id.y,t)-a,atTime(id.w,t)-b);
        if(startSide*dot(a-b,n)>0.)lo=t;else hi=t;
    }
    a=atTime(id.x,hi);b=atTime(id.z,hi);
    vec3 e=atTime(id.y,hi)-a,h=atTime(id.w,hi)-b;
    vec3 n=cross(e,h);
    float det=dot(n,n),s=dot(cross(b-a,h),n),t=dot(cross(b-a,e),n);
    if(det<1e-8||min(s,t)<0.||max(s,t)>det)return false;
    s/=det;t/=det;
    emitHit(id,vec4(1.-s,s,t-1.,-t),sign(startSide)*normalize(n));
    atomicAdd(hits[H_CAP+OUTER_COUNT].ids.z,1);
    return true;
}
void vertexFace(ivec3 f,ivec3 g,int face,int mask){
    vec3 a=p[g.x].old.xyz,u=p[g.y].old.xyz-a,v=p[g.z].old.xyz-a;
    float uu=dot(u,u),vv=dot(v,v),uv=dot(u,v),det=uu*vv-uv*uv;
    if(det<1e-10)return;
    for(int k=0;k<3;k++){
        if((mask&(1<<k))==0)continue;
        vec3 w=p[f[k]].old.xyz-a;
        float s=(dot(w,u)*vv-dot(w,v)*uv)/det,t=(dot(w,v)*uu-dot(w,u)*uv)/det;
        if((f.x<OUTER_COUNT)!=(g.x<OUTER_COUNT))
            sweepFace(f[k],g,face,w,u,v,f.x<OUTER_COUNT?1.:-1.,min(s,t)>=0.&&s+t<=1.);
        if(min(s,t)>=0.&&s+t<=1.){
            vec3 d=w-s*u-t*v;
            // Preserve layer order after a vertex crosses the opposing face.
            if((f.x<OUTER_COUNT)!=(g.x<OUTER_COUNT)){
                vec3 normal=normalize(cross(u,v))*(f.x<OUTER_COUNT?1.:-1.);
                d=normal*max(.0001,length(d));
            }
            emitHit(ivec4(f[k],g),vec4(1.,s+t-1.,-s,-t),d);
        }
    }
}
void accumulate(int i,vec3 shift);
// Test all three edges of one triangle against the other triangle.
bool pierces(ivec3 f,ivec3 g){
    vec3 a=p[g.x].x.xyz,u=p[g.y].x.xyz-a,v=p[g.z].x.xyz-a;
    vec3 n=cross(u,v);
    float det=dot(n,n);
    if(det<1.e-9)return false;
    for(int k=0;k<3;k++){
        vec3 l=p[f[k]].x.xyz-a,r=p[f[(k+1)%3]].x.xyz-a;
        float x=dot(l,n),y=dot(r,n);
        if(x*y>=0.)continue;
        vec3 q=mix(l,r,x/(x-y));
        float s=dot(cross(q,v),n),t=dot(cross(u,q),n);
        if(min(s,t)>=0.&&s+t<=det)return true;
    }
    return false;
}
void separateCut(ivec3 f,ivec3 g){
    if(!pierces(f,g)&&!pierces(g,f))return;
    vec3 a=p[g.x].x.xyz;
    vec3 n=cross(p[g.y].x.xyz-a,p[g.z].x.xyz-a);
    n*=inversesqrt(max(dot(n,n),1.e-10));
    // Move the jacket out of the shirt's tangent plane. Restrict displacement
    // per pass so a crease cannot shoot a particle across a neighbouring panel.
    for(int k=0;k<3;k++){
        float gap=dot(p[f[k]].x.xyz-a,n);
        if(gap<1.5)accumulate(f[k],n*min(4.,1.5-gap));
    }
}
void iterationPair(ivec3 f,ivec3 g,int mf,int mg,bool swept);
#if WELDED
int physicalNode(int i){
    vec2 ref=c[WELD_ALIAS+i].ids.xy;
    return pose[4*NB+1].w-1.+timeFraction()>=ref.y?int(ref.x):i;
}
#endif
void detect(int i,int mode){
    bool repair=mode==1;
    // Thread-only sweeps index every face, but only moving faces issue
    // queries. A moving/static pair is owned by its moving face.
    if(mode==4&&c[CF+i].data.w==0.)return;
    vec3 lo=c[CF+i].data.xyz,hi=c[CF+i].aux.xyz;
    ivec3 l=cell(lo),h=cell(hi),f=ivec3(c[CF+i].ids.xyz);
    if(repair&&f.x>=OUTER_COUNT)return;
    if(any(greaterThan(h-l,ivec3(20))))return;
    for(int x=l.x;x<=h.x;x++)for(int y=l.y;y<=h.y;y++)for(int z=l.z;z<=h.z;z++){
        ivec3 here=ivec3(x,y,z);
        for(int j=head[65536+hashCell(here)];j>=0;j=nodes[j].y){
            // Different x/y cells can share a bucket. At fixed x,y the odd z
            // hash multiplier is injective across the bounded range of a triangle.
            if(nodes[j].zw!=here.xy)continue;
            int b=nodes[j].x;
            if(b<=i&&(mode!=4||c[CF+b].data.w!=0.))continue;
            vec3 low=max(lo,c[CF+b].data.xyz);
            if(any(greaterThan(low,min(hi,c[CF+b].aux.xyz)))||cell(low)!=here)continue;
            ivec3 g=ivec3(c[CF+b].ids.xyz);
            if(repair){
                if(g.x>=OUTER_COUNT)separateCut(f,g);
                continue;
            }
            if(any(equal(g,ivec3(f.x)))||any(equal(g,ivec3(f.y)))||any(equal(g,ivec3(f.z))))continue;
#if WELDED
            // Once the whole corner has joined, exclude transitive neighbours
            // as well as the direct sleeve and side links below.
            if((f.x<OUTER_COUNT)==(g.x<OUTER_COUNT)){
                ivec3 a=ivec3(physicalNode(f.x),physicalNode(f.y),physicalNode(f.z));
                if(any(equal(a,ivec3(physicalNode(g.x))))||
                   any(equal(a,ivec3(physicalNode(g.y))))||
                   any(equal(a,ivec3(physicalNode(g.z)))))continue;
            }
#endif
            // Mated triangles become topological neighbours along the sewn boundary.
            if(SEWING!=0){
                ivec3 caps=ivec3(c[ADJ+f.x].data.w,c[ADJ+f.y].data.w,c[ADJ+f.z].data.w)-1;
                if(any(equal(caps,ivec3(g.x)))||any(equal(caps,ivec3(g.y)))||any(equal(caps,ivec3(g.z))))continue;
                ivec3 mates=ivec3(c[ADJ+f.x].data.x,c[ADJ+f.y].data.x,c[ADJ+f.z].data.x)-1;
                if(any(equal(mates,ivec3(g.x)))||any(equal(mates,ivec3(g.y)))||any(equal(mates,ivec3(g.z))))continue;
            }
            if(mode>=2){
                iterationPair(f,g,int(c[CF+i].ids.w),int(c[CF+b].ids.w),mode>=3);
                continue;
            }
            bool layered=(f.x<OUTER_COUNT)!=(g.x<OUTER_COUNT);
            int mf=layered?int(c[CF+i].ids.w):63,mg=layered?int(c[CF+b].ids.w):63;
            vertexFace(f,g,b,mf);vertexFace(g,f,i,mg);
            for(int s=0;s<3;s++)for(int t=0;t<3;t++){
                if((mf&(8<<s))==0||(mg&(8<<t))==0)continue;
                ivec4 id=ivec4(f[s],f[(s+1)%3],g[t],g[(t+1)%3]);
                vec3 u=p[id.y].old.xyz-p[id.x].old.xyz,v=p[id.w].old.xyz-p[id.z].old.xyz,w=p[id.x].old.xyz-p[id.z].old.xyz;
                if(layered&&sweepEdges(id,u,v,w))continue;
                float a=dot(u,u),m=dot(u,v),r=dot(v,v),d=dot(u,w),e=dot(v,w),det=a*r-m*m;
                if(min(a,r)<1e-10)continue;
                float s1=det>1e-10?clamp((m*e-r*d)/det,0.,1.):0.;
                float t1=clamp((m*s1+e)/r,0.,1.);
                s1=clamp((m*t1-d)/a,0.,1.);
                emitHit(id,vec4(1.-s1,s1,t1-1.,-t1),w+s1*u-t1*v);
            }
        }
    }
}
void accumulate(int i,vec3 shift){
    ivec3 d=ivec3(round(clamp(shift,vec3(-20),vec3(20))*65536.));
    atomicAdd(p[i].delta.x,d.x);atomicAdd(p[i].delta.y,d.y);atomicAdd(p[i].delta.z,d.z);
    if(atomicAdd(p[i].delta.w,1)>=1600)atomicOr(errors,16);
}
// Sewing can move a vertex back through a patch after the Jacobi sweep.
// Re-evaluate oriented vertex-face contacts against the sewn positions.
// The shirt stays fixed during this split correction. Rejoin both sides
// of the sleeve cap afterwards so a correction cannot unzip the seam.
void guardPatch(int j){
    Contact h=hits[j];
    if((h.ids.x<OUTER_COUNT)==(h.ids.y<OUTER_COUNT))return;
    ivec3 f=h.ids.yzw;
    vec3 a=p[f.x].x.xyz,b=p[f.y].x.xyz,d=p[f.z].x.xyz;
    vec3 n=cross(b-a,d-a);
    n*=inversesqrt(max(1.e-10,dot(n,n)));
    vec3 point=p[h.ids.x].x.xyz;
    float gap=dot(n,point-a)*(h.ids.x<OUTER_COUNT?1.:-1.);
    // At the armhole two separate panel vertices share the correction
    // when the cap seam is rejoined. Preserve the full contact thickness.
    bool cap=c[ADJ+h.ids.x].data.w>0.||c[ADJ+f.x].data.w>0.||
             c[ADJ+f.y].data.w>0.||c[ADJ+f.z].data.w>0.;
    float clearance=cap?5.5:3.;
    if(gap>=clearance||gap< -9.)return;
    vec3 weights=bary(point,a,b,d);
    vec3 diff=point-(weights.x*a+weights.y*b+weights.z*d);
    if(dot(diff,diff)-gap*gap>9.)return;
    vec3 dx=n*min(4.,clearance-gap);
    if(h.ids.x<OUTER_COUNT)accumulate(h.ids.x,dx);
    else for(int k=0;k<3;k++)if(weights[k]>.01)
        accumulate(f[k],dx*weights[k]/dot(weights,weights));
}
void projectPair(int j){
    if(j>=min(pairs,H_CAP))return;
    Contact h=hits[j];float penetration=shell;
    if((h.ids.x<OUTER_COUNT)!=(h.ids.z<OUTER_COUNT))penetration=5.;
    for(int k=0;k<4;k++)penetration-=h.w[k]*dot(h.plane.xyz,p[h.ids[k]].x.xyz);
    if(penetration<=1e-5)return;
    if(iter>=0)atomicAdd(pushes,1);
    for(int k=0;k<4;k++){
        int i=h.ids[k];
        if(h.w[k]!=0.)accumulate(i,h.plane.xyz*(penetration*h.w[k]*p[i].x.w/h.plane.w));
    }
}
)glsl";
static constexpr auto solveSource = R"glsl(
vec3 limitedSupport(vec3 d){return d*min(1.,5./max(length(d),1e-6));}
float assemblyFrame(){return pose[4*NB+1].w-1.+timeFraction();}
// Separate dispatch so sleeve and body seams can share corner particles.
void attachSleeve(int i){
    int j=int(c[ADJ+i].data.w)-1;
    if(j<=i)return;
    vec3 d=p[j].x.xyz-p[i].x.xyz;
    float l=length(d);
    float slack=c[ADJ+i].aux.x*(1.-smoothstep(0.,68.,assemblyFrame()));
    if(l<=slack||l<1e-6)return;
    float a=p[i].x.w,b=p[j].x.w;
    vec3 dx=d*((l-slack)/(l*max(1e-6,a+b)));
    p[i].x.xyz+=a*dx;p[j].x.xyz-=b*dx;
}
void sewEdge(int i){
    vec3 seam=c[ADJ+i].data.xyz;
    int j=int(seam.x)-1;
    if(j<=i)return;
    float age=assemblyFrame()-seam.y*120.-seam.z*32.;
    if(seam.y==0.){
        // Let the shirt settle before releasing the jacket shoulders.
        float lead=OUTER_COUNT>0&&i>=OUTER_COUNT?16.:0.;
        float grip=1.-smoothstep(230.,267.,assemblyFrame()+lead);
        p[i].x.xyz=mix(p[i].x.xyz,target(i),grip);
        p[j].x.xyz=mix(p[j].x.xyz,target(j),grip);
    }
    if(seam.y>0.){
        float hold=smoothstep(25.,130.,assemblyFrame())*(1.-smoothstep(235.,265.,assemblyFrame()));
        vec3 center=.5*(p[i].x.xyz+p[j].x.xyz);
        vec3 guide=.5*(target(i)+target(j));
        vec3 delta=(guide-center)*hold;
        p[i].x.xyz+=delta;p[j].x.xyz+=delta;
    }
    if(age<=0.)return;
    // Unilateral thread: only take up slack, never force two nearby edges apart.
    float slack=(i<OUTER_COUNT?612.:460.)*(1.-smoothstep(0.,82.,age));
    vec3 d=p[j].x.xyz-p[i].x.xyz;
    float l=length(d);
    if(l<=slack||l<1e-6)return;
    float a=p[i].x.w,b=p[j].x.w;
    vec3 dx=d*((l-slack)/(l*max(1e-6,a+b)));
    p[i].x.xyz+=a*dx;p[j].x.xyz-=b*dx;
}
// Both the outer pocket and the inner back lining lie on the +X cross +Y
// side of their base panel. Constrain normal distance only, preserving slip.
vec4 layerPlane(int i){
    ivec3 ref=ivec3(c[ADJ+i].aux.yzw);
    if(ref.x<=0)return vec4(0,0,0,1000);
    vec3 a=p[ref.x-1].x.xyz;
    vec3 n=cross(p[ref.y].x.xyz-a,p[ref.z].x.xyz-a);
    n*=inversesqrt(max(dot(n,n),1.e-12));
    return vec4(n,dot(n,p[i].x.xyz-a));
}
void separateLayers(int i){
    vec4 plane=layerPlane(i);
    if(plane.w>=shell)return;
    int a=int(c[ADJ+i].aux.y)-1;
    vec3 dx=plane.xyz*(min(shell-plane.w,5.)/max(1.e-8,p[a].x.w+p[i].x.w));
    accumulate(i,dx*p[i].x.w);
    accumulate(a,-dx*p[a].x.w);
}
// Sewing and contact averaging can cancel a layer correction. Project only
// the free overlay, whose three base vertices are read-only in this pass.
float skinGap(int i){
    // Keep a fitting allowance while the sewing guides stretch the panels.
    // Relax it on release so the two layers can slide through the axilla.
    float gap=CLEARANCE;
    if(OUTER_COUNT>0){
        float release=smoothstep(268.,318.,assemblyFrame());
        gap=i<OUTER_COUNT?(c[ADJ+i].aux.y==0.?mix(19.,16.,release):16.):mix(10.,7.5,release);
    }
    return gap+(SEWING!=0 && c[ADJ+i].aux.y<0. ? shell : 0.);
}
// Registered contact is unilateral. Use the current area-weighted normal
// of the shirt, with equal/opposite impulses and Coulomb-limited sliding.
// Retain the material point on the shirt until it separates or slides off.
void trackPatch(int i){
    int slot=ADJ+N+i,key=hits[H_CAP+i].ids.x;
    vec4 cache=c[slot].data;
    int face=int(cache.x)-1;
    if(face>=0){
        ivec3 f=ivec3(c[CF+face].ids.xyz);
        vec3 a=p[f.x].x.xyz,b=p[f.y].x.xyz,d=p[f.z].x.xyz;
        vec3 diff=p[i].x.xyz-(a*cache.y+b*cache.z+d*cache.w);
        if(dot(diff,diff)>81.||key<CF_COUNT)face=-1;
        else if(tick==0)atomicAdd(hits[H_CAP+OUTER_COUNT].ids.y,1);
    }
    if(face<0&&key!=2147483647){
        face=key%CF_COUNT;
        ivec3 f=ivec3(c[CF+face].ids.xyz);
        cache=vec4(float(face+1),bary(p[i].x.xyz,p[f.x].x.xyz,p[f.y].x.xyz,p[f.z].x.xyz));
    }
    c[slot].data=face>=0?cache:vec4(0);
}
void patchContact(int i){
    vec4 cache=c[ADJ+N+i].data;
    if(cache.x<1.)return;
    ivec3 f=ivec3(c[CF+int(cache.x)-1].ids.xyz);
    vec3 a=p[f.x].x.xyz,b=p[f.y].x.xyz,d=p[f.z].x.xyz;
    vec3 n=cross(b-a,d-a);
    n*=inversesqrt(max(1.e-9,dot(n,n)));
    vec3 r=p[i].x.xyz-(a*cache.y+b*cache.z+d*cache.w);
    float gap=dot(r,n);
    if(gap>=5.||dot(r,r)>144.)return;
    vec3 tangent=r-n*gap;
    float push=min(5.,5.-gap);
    vec3 dx=n*push-tangent*min(.35,.28*push/max(1.e-6,length(tangent)));
    vec3 mass=vec3(p[f.x].x.w,p[f.y].x.w,p[f.z].x.w);
    dx/=max(1.e-9,p[i].x.w+dot(mass,cache.yzw*cache.yzw));
    accumulate(i,dx*p[i].x.w);
    for(int k=0;k<3;k++)accumulate(f[k],-dx*mass[k]*cache[k+1]);
}
void interGarment(int i){
    patchContact(i);
    int a=int(c[ADJ+N+i].ids.x)-1;
    if(a<0)return;
    vec3 n=vec3(0);
    for(int j=int(c[ADJ+a].ids.z);j<int(c[ADJ+a].ids.w);j++){
        ivec3 f=ivec3(c[int(c[j].ids.z)].ids.xyz);
        n+=cross(p[f.y].x.xyz-p[f.x].x.xyz,p[f.z].x.xyz-p[f.x].x.xyz);
    }
    n*=inversesqrt(max(1.e-10,dot(n,n)));
    vec3 d=p[i].x.xyz-p[a].x.xyz;
    float gap=dot(n,d);
    float thickness=(c[ADJ+i].aux.y<0.?2.6:1.6)*shell;
    if(gap>=thickness)return;
    float push=min(5.,thickness-gap);
    vec3 slip=d-(p[i].old.xyz-p[a].old.xyz);
    slip-=n*dot(n,slip);
    vec3 corr=n*push-slip*min(1.,.28*push/max(length(slip),1.e-6));
    corr/=max(1e-9,p[i].x.w+p[a].x.w);
    accumulate(i,corr*p[i].x.w);
    accumulate(a,-corr*p[a].x.w);
}
void guardLayer(int i){
    vec4 plane=layerPlane(i);
    if(plane.w<2.5)p[i].x.xyz+=plane.xyz*min(8.,2.5-plane.w);
}
void inspectShirt(int i){
    if(i==0&&OUTER_COUNT>0){
        features[2+7*N+CF_COUNT]=float(hits[H_CAP+OUTER_COUNT].ids.x);
        features[5+7*N+CF_COUNT]=float(hits[H_CAP+OUTER_COUNT].ids.w);
        features[4+7*N+CF_COUNT]=float(hits[H_CAP+OUTER_COUNT].ids.z);
        features[3+7*N+CF_COUNT]=float(hits[H_CAP+OUTER_COUNT].ids.y);
    }
    vec3 move;
    if(i<N){
        int j=int(c[ADJ+i].data.x)-1;
        int k=int(c[ADJ+i].data.w)-1;
        features[2+5*N+CF_COUNT+i]=k>i?distance(p[i].x.xyz,p[k].x.xyz):-1.;
        features[2+6*N+CF_COUNT+i]=layerPlane(i).w;
        features[2+i]=j>i?distance(p[i].x.xyz,p[j].x.xyz):-1.;
        features[2+2*N+CF_COUNT+i]=p[i].x.y;
        features[2+3*N+CF_COUNT+i]=p[i].x.x;
        features[2+4*N+CF_COUNT+i]=p[i].x.z;
        features[2+N+i]=nearest(p[i].x.xyz,move).w;
    }
    if(i<CF_COUNT){
        ivec3 f=ivec3(c[CF+i].ids.xyz);
        features[2+2*N+i]=nearest((p[f.x].x.xyz+p[f.y].x.xyz+p[f.z].x.xyz)/3.,move).w;
    }
}
void predictVertex(int i){
    if(i<OUTER_COUNT){
        hits[H_CAP+i].ids.x=2147483647;
        if(tick==0&&pose[4*NB+1].w<=1.)c[ADJ+N+i].data=vec4(0);
    }
    vec3 x=p[i].x.xyz,move;
    p[i].anchor=vec4(0);
    p[i].delta=ivec4(0);
    if(p[i].x.w==0.)x=target(i);
    p[i].old.xyz=x;
    vec4 plane=closestBody(x,move,SKIN_ENABLED!=0);
    plane.w-=skinGap(i);
    p[i].plane=plane;p[i].motion.xyz=move;
    if(p[i].x.w>0.){
        vec3 force=vec3(0);
        for(int j=int(c[ADJ+i].ids.z);j<int(c[ADJ+i].ids.w);j++)force+=c[int(c[j].ids.z)].aux.xyz;
        p[i].v.xyz+=force*(DT*1000.*p[i].x.w);
        p[i].v.y-=9810.*DT;
        x+=p[i].v.xyz*DT;
        if(SEWING!=0){
            float t=assemblyFrame()+(OUTER_COUNT>0&&i>=OUTER_COUNT?16.:0.);
            float hold=p[i].old.w>0.?1.-smoothstep(218.,260.,t):1.-smoothstep(55.,150.,t);
            x+=limitedSupport(target(i)-x)*hold*(p[i].old.w>0.?.22:.12);
        }
    }
    p[i].x.xyz=x;
}
void anchorVertex(int i){
    vec3 x=p[i].x.xyz;
    if(ANCHOR>0.&&p[i].old.w>0.){
        float c0=1./max(ANCHOR*DT*DT,1e-10);
        vec3 dl=(target(i)-x-c0*p[i].anchor.xyz)/(p[i].x.w+c0);
        p[i].anchor.xyz+=dl;x+=p[i].x.w*dl;
    }
    p[i].x.xyz=x;
}
void airForce(int i){
    ivec3 f=ivec3(c[CF+i].ids.xyz);
    vec3 n=cross(p[f.y].x.xyz-p[f.x].x.xyz,p[f.z].x.xyz-p[f.x].x.xyz);
    vec3 air=-(p[f.x].v.xyz+p[f.y].v.xyz+p[f.z].v.xyz)/3000.;
    float speed=dot(n,air)/max(1.e-9,length(n));
    c[CF+i].aux.xyz=n*(1.225*DRAG*speed*abs(speed)*1.e-6/12.);
}
void solveSpring(int j){
    ivec2 id=ivec2(c[j].ids.xy);int a=id.x,b=id.y;
    float wa=p[a].x.w,wb=p[b].x.w;
    if(wa+wb==0.)return;
    vec3 d=p[a].x.xyz-p[b].x.xyz;
    float l=length(d);if(l<1e-7)return;
    float alpha=c[j].data.y,lambda=iter==0?0.:c[j].aux.x;
    // Modest over-relaxation compensates for the short colored sweeps.
    float dl=1.28*(c[j].data.x-l-alpha*lambda)/(wa+wb+alpha);
    c[j].aux.x=lambda+dl;

    p[a].x.xyz+=d*(wa*dl/l);p[b].x.xyz-=d*(wb*dl/l);
}
void lockYarn(int j){
    ivec2 id=ivec2(c[j].ids.xy);int a=id.x,b=id.y;
    vec3 d=p[a].x.xyz-p[b].x.xyz;
    float l=length(d),wa=p[a].x.w,wb=p[b].x.w;
    // Symmetric strain guard for the parallel solve, including compression.
    float limit=clamp(l,2.*c[j].data.x-c[j].data.z,c[j].data.z);
    if(l==limit||l<1e-7||wa+wb==0.)return;
    vec3 correction=d*((limit-l)/(l*(wa+wb)));
    p[a].x.xyz+=wa*correction;p[b].x.xyz-=wb*correction;
}
void solveFold(int j){
    ivec4 id=ivec4(c[j].ids);
    vec3 a=p[id.x].x.xyz,e=p[id.y].x.xyz-a,u=p[id.z].x.xyz-a,v=p[id.w].x.xyz-a;
    float L=length(e);if(L<1e-7)return;
    e/=L;
    vec3 l=cross(e,u),r=cross(e,v);
    if(min(dot(l,l),dot(r,r))<1e-10)return;
    vec3 g[4];
    g[2]=-l/dot(l,l);g[3]=r/dot(r,r);
    g[1]=-(g[2]*dot(e,u)+g[3]*dot(e,v))/L;g[0]=-g[1]-g[2]-g[3];
    float err=c[j].data.x-atan(dot(l,v),dot(l,r));
    err-=6.28318530718*round(err/6.28318530718);
    float alpha=c[j].data.y;
    if(c[j].data.z>0.){
        float strain=max(p[id.x].grad.w,p[id.y].grad.w);
        alpha/=max(.001,1.-c[j].data.z*smoothstep(.01,.07,strain));
    }
    float denom=alpha;
    for(int k=0;k<4;k++)denom+=p[id[k]].x.w*dot(g[k],g[k]);
    float lambda=iter==0?0.:c[j].aux.x;
    float dl=(err-alpha*lambda)/denom;
    c[j].aux.x=lambda+dl;
    for(int k=0;k<4;k++)p[id[k]].x.xyz+=g[k]*(p[id[k]].x.w*dl);
}
// The shoulder can pass between vertices of a stretched panel. Sample
// triangle interiors as well, then gather corrections without write races.
void panelContact(int i){
    ivec3 f=ivec3(c[CF+i].ids.xyz);
    vec3 a=p[f.x].x.xyz,b=p[f.y].x.xyz,d=p[f.z].x.xyz;
    if(min(p[f.x].plane.w,min(p[f.y].plane.w,p[f.z].plane.w))>8.)return;
    vec3 move;
    vec4 plane=nearest((a+b+d)/3.,move);
    float push=.85*(OUTER_COUNT>0?skinGap(f.x):CLEARANCE)-plane.w;
    if(OUTER_COUNT>0&&f.x>=OUTER_COUNT)
        push=max(push,14.*(1.-smoothstep(265.,300.,assemblyFrame()))-plane.w);
    if(push>0.)for(int k=0;k<3;k++)accumulate(f[k],plane.xyz*min(push,8.));
}
void midpoint(int j){
    int a=int(c[j].ids.x),b=int(c[j].ids.y);
    if(min(p[a].plane.w,p[b].plane.w)>8.)return;
    float w=p[a].x.w+p[b].x.w;if(w==0.)return;
    vec3 move;
    vec4 plane=nearest((p[a].x.xyz+p[b].x.xyz)*.5,move);
    float push=.65*CLEARANCE-plane.w;
    if(push>0.){
        accumulate(a,plane.xyz*(2.*push*p[a].x.w/w));
        accumulate(b,plane.xyz*(2.*push*p[b].x.w/w));
    }
}
void applyGuard(int i){
    if(p[i].delta.w>0){
        vec3 d=vec3(p[i].delta.xyz)/(65536.*float(p[i].delta.w));
        p[i].x.xyz+=d;
        p[i].grad.xyz+=d;
        p[i].delta=ivec4(0);
    }
}
void applyMidpoint(int i){
    if(p[i].delta.w>0){
        p[i].x.xyz+=vec3(p[i].delta.xyz)/(65536.*float(p[i].delta.w));
        p[i].delta=ivec4(0);
    }
}
void projectVertex(int i){
    if(p[i].x.w==0.)return;
    vec3 x=p[i].x.xyz;
    if(iter==0)p[i].grad.xyz=vec3(0);
    if(p[i].delta.w>0){
        vec3 correction=vec3(p[i].delta.xyz)/(65536.*float(p[i].delta.w));
        x+=correction;
        p[i].grad.xyz+=correction;
        p[i].delta=ivec4(0);
    }
    vec3 n=p[i].plane.xyz;
    float pen=-p[i].plane.w-dot(x-p[i].old.xyz,n);
    if(pen>0.){
        atomicAdd(bodyPushes,1);
        x+=pen*n;
        vec3 d=x-p[i].old.xyz-p[i].motion.xyz;
        vec3 t=d-n*dot(n,d);
        x-=t*min(1.,FRICTION*pen/max(length(t),1e-9));
    }
    p[i].x.xyz=x;
}
void finishVertex(int i){
    if(p[i].x.w==0.)return;
    vec3 x=p[i].x.xyz,move;
    vec4 plane=nearest(x,move);
    float push=skinGap(i)-plane.w;
    if(push>0.){
        x+=plane.xyz*push;
        atomicAdd(bodyPushes,1);
    }
    vec3 d=x-p[i].old.xyz;
    if(push>0.){
        d-=move;
        float vn=dot(d,plane.xyz);
        vec3 t=d-plane.xyz*vn;
        d=move+max(0.,vn)*plane.xyz+t*(1.-min(1.,FRICTION*push/max(1e-9,length(t))));
    }
    p[i].x.xyz=x;
    // Split contact stabilization: cancel artificial outward speed, retain actual separation.
    vec3 correction=p[i].grad.xyz;
    float len=length(correction);
    if(len>1e-6){
        vec3 n=correction/len;
        d-=n*max(0.,dot(d,n)-max(0.,DT*dot(p[i].v.xyz,n)));
    }
    p[i].v.xyz=d*(DAMP/DT);
    if(SEWING!=0)p[i].v.xyz*=mix(.93,.989,smoothstep(210.,300.,assemblyFrame()));
    if(isnan(dot(d,d))||length(d)>50000.*DT)atomicOr(errors,8);
}
void gradient(int i){
    vec3 grad=vec3(0);
    float load=0.;
    int a=int(c[ADJ+i].ids.x),b=int(c[ADJ+i].ids.y);
    for(int k=a;k<b;k++){
        int j=int(c[k].ids.x),other=int(c[k].ids.y);
        vec3 d=p[i].x.xyz-p[other].x.xyz;
        float l=length(d);
        grad+=d*((l-c[j].data.x)/(max(1.e-7,l)*c[j].data.y));
        if(c[j].data.w>0.)load=max(load,length(p[i].old.xyz-p[other].old.xyz)/c[j].data.x-1.);
    }
    float w=p[i].x.w;
    if(w>0.){
        float err=min(0.,p[i].plane.w+dot(p[i].x.xyz-p[i].old.xyz,p[i].plane.xyz));
        grad+=p[i].plane.xyz*(err/w);
        grad-=vec3(p[i].delta.xyz)/(65536.*w);
    }
    p[i].grad=vec4(w>0.?grad:vec3(0),load);
    p[i].delta=ivec4(0);
}
shared float partial[128];
float reduceSum(float v){
    int i=int(gl_LocalInvocationID.x);
    partial[i]=v;barrier();
    for(int stride=64;stride>0;stride>>=1){
        if(i<stride)partial[i]+=partial[i+stride];
        barrier();
    }
    return partial[0];
}
void encode(int i){
    float sum=0.;
    for(int k=i;k<N;k+=128)sum+=dot(p[k].grad.xyz,p[k].grad.xyz);
    float rms=sqrt(max(reduceSum(sum)/(3.*FREE_COUNT),1.e-30));
    for(int k=i;k<N;k+=128){
        vec3 f=10.*tanh(p[k].grad.xyz/(10.*rms));
        for(int j=0;j<9;j++)features[9*k+j]=j<3?f[j]:0.;
    }
}
void propose(int i){
    if(p[i].x.w==0.)return;
    vec3 shift;
    for(int k=0;k<3;k++)shift[k]=.1*exp(2.*tanh(scaleOut[k]*.5)-1.)*tanh(direction[3*i+k]);
    // Bound the explicit predictor by the local mass-weighted descent direction.
    float descent=-dot(p[i].grad.xyz,shift);
    if(descent>0.)p[i].x.xyz+=shift*min(1.,descent*p[i].x.w/max(dot(shift,shift),1.e-14));
}
)glsl";
