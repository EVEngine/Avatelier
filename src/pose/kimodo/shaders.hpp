#pragma once
namespace km::glsl {
inline constexpr char projection[] = R"glsl(
#version 450
layout(local_size_x=16,local_size_y=16) in;
layout(binding=0) readonly buffer X {vec4 x[];};
layout(binding=1) readonly buffer W {vec4 w[];};
layout(binding=2) readonly buffer Bias {vec4 bias[];};
layout(binding=3) writeonly buffer Y {vec4 y[];};
shared vec4 lhs[64][5], rhs[16][16];
void main(){
    int tx=int(gl_LocalInvocationID.x), ty=int(gl_LocalInvocationID.y);
    int lane=ty*16+tx, base=int(gl_WorkGroupID.y)*64;
    int col=int(gl_GlobalInvocationID.x);
    vec4 acc[4];
    for(int j=0;j<4;j++) acc[j]=vec4(0.);
    for(int k=0;k<K;k+=16){
        int r=lane/4;
        lhs[r][lane%4]=base+r<M?x[(base+r)*(K/4)+k/4+lane%4]:vec4(0.);
        rhs[ty][tx]=w[(k+ty)*(D/4)+col];
        barrier();
        for(int j=0;j<4;j++){
            vec4 w0=rhs[4*j][tx],w1=rhs[4*j+1][tx],w2=rhs[4*j+2][tx],w3=rhs[4*j+3][tx];
            for(int t=0;t<4;t++){
                vec4 v=lhs[ty+t*16][j];
                acc[t]+=v.x*w0;
                acc[t]+=v.y*w1;
                acc[t]+=v.z*w2;
                acc[t]+=v.w*w3;
            }
        }
        barrier();
    }
    for(int j=0;j<4;j++){
        int row=base+ty+j*16;
        vec4 v=acc[j]+bias[col];
        ACTIVATE
        if(row<M) y[row*(D/4)+col]=v;
    }
}
)glsl";
inline constexpr char attention[] = R"glsl(
shared float scores[N], temp[128], query[128];
void main(){
    int lane=int(gl_LocalInvocationID.x), group=int(gl_WorkGroupID.x+gl_WorkGroupID.y*65535u);
    if(group>=ROWS*8)return;
    int row=group/8, head=(group%8)*128, offset=(row/N)*N;
#ifdef PACK
    query[lane]=a[row*1024+head+lane];
#else
    query[lane]=a[row*3072+head+lane];
#endif
    barrier();
    float peak=-3.4e38;
    for(int j=lane;j<N;j+=128){
        float s=0.;
#ifdef PACK
        for(int k=0;k<128;k++) s+=query[k]*a[(1024+head+k)*ROWS+offset+j];
#else
        for(int k=0;k<128;k++) s+=query[k]*a[(offset+j)*3072+1024+head+k];
#endif
        scores[j]=s*0.08838834765;
        peak=max(peak,scores[j]);
    }
    temp[lane]=peak;
    barrier();
    for(int d0=64;d0>0;d0/=2){
        if(lane<d0) temp[lane]=max(temp[lane],temp[lane+d0]);
        barrier();
    }
    peak=temp[0];
    barrier();
    float total=0.;
    for(int j=lane;j<N;j+=128){
        scores[j]=exp(scores[j]-peak);
        total+=scores[j];
    }
    temp[lane]=total;
    barrier();
    for(int d0=64;d0>0;d0/=2){
        if(lane<d0) temp[lane]+=temp[lane+d0];
        barrier();
    }
    float value=0.;
#ifdef PACK
    for(int j=0;j<N;j++) value+=scores[j]*a[(2*ROWS+offset+j)*1024+head+lane];
    packedOut[row*1024+head+lane]=float16_t(value/temp[0]);
#else
    for(int j=0;j<N;j++) value+=scores[j]*a[(offset+j)*3072+2048+head+lane];
    b[row*1024+head+lane]=value/temp[0];
#endif
}
)glsl";
inline constexpr char norm[] = R"glsl(
shared float tmp[128];
float reduceSum(float x,int lane){
    tmp[lane]=x;
    barrier();
    for(int step0=64;step0>0;step0/=2){
        if(lane<step0) tmp[lane]+=tmp[lane+step0];
        barrier();
    }
    float result=tmp[0];
    barrier();
    return result;
}
void main(){
    int lane=int(gl_LocalInvocationID.x), base=int(gl_WorkGroupID.x)*1024;
    float vals[8], sum=0.;
    for(int k=0;k<8;k++){
        int i=base+lane+k*128;
        vals[k]=a[i]+b[i];
        sum+=vals[k];
    }
    float mean=reduceSum(sum,lane)/1024.;
    float var=0.;
    for(int k=0;k<8;k++){
        vals[k]-=mean;
        var+=vals[k]*vals[k];
    }
    float scale=inversesqrt(reduceSum(var,lane)/1024.+1e-5);
    for(int k=0;k<8;k++){
        int j=lane+k*128;
        a[base+j]=vals[k]*scale*c[j]+d[j];
#ifdef PACK
        packedOut[base+j]=float16_t(a[base+j]);
#endif
    }
}
)glsl";
inline constexpr char phase[] = R"glsl(
            int col=i%1024;
            float freq=pow(10000.,-float(col/2)/512.);
            float phase=float(i/1024)*freq;
            a[i]=(col%2==0)?sin(phase):cos(phase);
            if(i<1024){
                phase=d[int(c[0])*3]*freq;
                b[i]=(col%2==0)?sin(phase):cos(phase);
            }
)glsl";
inline constexpr char join[] = R"glsl(
                int row=(i/1024)%N, index=i%(N*1024);
                float value=i<1024?b[i]:row<50?g[i%1024]:row==50?c[i%1024]:row==51?d[i%1024]:e[i-(i/(N*1024)+1)*52*1024];
                a[i]=value+f[index];
#ifdef PACK
                packedOut[i]=float16_t(a[i]);
#endif
)glsl";
inline constexpr char mask[] = R"glsl(
                int col=i%738;
                b[i]=col<369?a[(i/738%F)*369+col]:0.;
)glsl";
inline constexpr char local[] = R"glsl(
                int row=i/737, col=i%737;
                if(col>=4){
                    e[i]=col<368?d[(row%F)*369+col+1]:0.;
                    return;
                }
                int j=min(row,(row/F+1)*F-2)*5;
                float v;
                if(col==0){
                    vec2 u=vec2(a[j+3]*b[8]+b[3],a[j+4]*b[9]+b[4]);
                    vec2 w=vec2(a[j+8]*b[8]+b[3],a[j+9]*b[9]+b[4]);
                    v=30.*atan(u.x*w.y-u.y*w.x,dot(u,w));
                }else if(col==3){
                    v=a[row*5+1]*b[6]+b[1];
                }else{
                    int k=(col-1)*2;
                    v=30.*(a[j+5+k]-a[j+k])*b[5+k];
                }
                e[i]=(v-c[col])/c[4+col];
)glsl";
inline constexpr char ddim[] = R"glsl(
    int row=i/369, j=i%369;
    float cond=j<5?e[row*5+j]:f[row*364+j-5];
    float value=cond;
    if(GUIDED){
        float neutral=j<5?e[(row+F)*5+j]:f[(row+F)*364+j-5];
        value=neutral+2.*(cond-neutral);
    }
    int t=int(c[0])*3;
    if(t==0){ b[i]=value; return; }
    float alpha=d[t+1], prev=d[t+2];
    float eps=(a[i]-sqrt(alpha)*value)/sqrt(1.-alpha);
    a[i]=sqrt(prev)*value+sqrt(1.-prev)*eps;
)glsl";
inline constexpr char decode[] = R"glsl(
            if(e[0]!=0.) return;
            int row=i/30, j=i%30*3, start=row*369, r=90+2*j;
            vec3 x,y;
            for(int k=0;k<3;k++){
                float p=a[start+5+j+k]*c[364+j+k]+c[j+k];
                if(k!=1) p+=a[start+k]*b[5+k]+b[k];
                d[i*12+k]=p;
                x[k]=a[start+5+r+k]*c[364+r+k]+c[r+k];
                y[k]=a[start+8+r+k]*c[367+r+k]+c[r+k+3];
            }
            x=normalize(x);
            vec3 z=normalize(cross(x,y));
            y=cross(z,x);
            for(int k=0;k<3;k++){
                d[i*12+3+3*k]=x[k];
                d[i*12+4+3*k]=y[k];
                d[i*12+5+3*k]=z[k];
            }
)glsl";
inline constexpr char reduce[] = R"glsl(
shared float partial[128];
float reduceSum(float value, int lane){
    partial[lane]=value;
    barrier();
    for(int stride=64;stride>0;stride/=2){
        if(lane<stride) partial[lane]+=partial[lane+stride];
        barrier();
    }
    return partial[0];
}
)glsl";
inline constexpr char linear[] = R"glsl(
#version 450
layout(local_size_x=128) in;
layout(binding=0) readonly buffer X { float x[]; };
layout(binding=1) readonly buffer W { uint w[]; };
layout(binding=2) writeonly buffer Y { float y[]; };
shared vec4 sums[2][128];
void main(){
    int lane=int(gl_LocalInvocationID.x);
    int row=int(gl_WorkGroupID.y)*8, col=int(gl_WorkGroupID.x);
    vec4 acc[2];
    acc[0]=acc[1]=vec4(0.);
    for(int j=lane;j<K/2;j+=128){
        vec2 weight=unpackHalf2x16(w[col*(K/2)+j]);
        for(int t=0;t<8;t++){
            int offset=min(row+t,T-1)*K+2*j;
            acc[t/4][t%4]+=dot(vec2(x[offset],x[offset+1]),weight);
        }
    }
    sums[0][lane]=acc[0];
    sums[1][lane]=acc[1];
    barrier();
    for(int stride=64;stride>0;stride/=2){
        if(lane<stride){
            sums[0][lane]+=sums[0][lane+stride];
            sums[1][lane]+=sums[1][lane+stride];
        }
        barrier();
    }
    if(lane<8 && row+lane<T) y[(row+lane)*D+col]=sums[lane/4][0][lane%4];
}
)glsl";
inline constexpr char rms[] = R"glsl(
void main(){
    int lane=int(gl_LocalInvocationID.x), base=int(gl_WorkGroupID.x)*4096;
    float sum=0.;
    for(int j=lane;j<4096;j+=128) sum+=a[base+j]*a[base+j];
    float scale=inversesqrt(reduceSum(sum,lane)/4096.+1e-5);
    for(int j=lane;j<4096;j+=128){
        float v=a[base+j]*scale*b[j];
#ifdef PACK
        packedOut[base+j]=float16_t(v);
#else
        c[base+j]=v;
#endif
    }
}
)glsl";
inline constexpr char bidirectional[] = R"glsl(
shared float scores[512], q[128], temp[128];
void main(){
    int lane=int(gl_LocalInvocationID.x), group=int(gl_WorkGroupID.x);
    int T=int(e[1]);
    int kv=group%32/4*128;
    q[lane]=a[group*128+lane];
    barrier();
    float peak=-3.4e38;
    for(int t=lane;t<T;t+=128){
        float sum=0.;
        for(int k=0;k<128;k++) sum+=q[k]*b[t*1024+kv+k];
        scores[t]=sum*0.08838834765;
        peak=max(peak,scores[t]);
    }
    temp[lane]=peak;
    barrier();
    for(int s=64;s>0;s/=2){
        if(lane<s) temp[lane]=max(temp[lane],temp[lane+s]);
        barrier();
    }
    peak=temp[0];
    barrier();
    float total=0.;
    for(int t=lane;t<T;t+=128){
        scores[t]=exp(scores[t]-peak);
        total+=scores[t];
    }
    temp[lane]=total;
    barrier();
    for(int s=64;s>0;s/=2){
        if(lane<s) temp[lane]+=temp[lane+s];
        barrier();
    }
    float value=0.;
    for(int t=0;t<T;t++) value+=scores[t]*c[t*1024+kv+lane];
#ifdef PACK
    packedOut[group*128+lane]=float16_t(value/temp[0]);
#else
    d[group*128+lane]=value/temp[0];
#endif
}
)glsl";
inline constexpr char rope[] = R"glsl(
            int j=(i/64)*128+i%64;
            float angle=float(j/W)*pow(500000.,-float(i%64)/64.);
            vec2 xy=vec2(a[j],a[j+64]);
            vec2 rot=xy*cos(angle)+vec2(-xy.y,xy.x)*sin(angle);
            a[j]=rot.x; a[j+64]=rot.y;
)glsl";
inline constexpr char gather[] = R"glsl(
            int token=int(a[i/2048]);
            if(token/4096!=int(d[0])) return;
            vec2 entry=unpackHalf2x16(floatBitsToUint(b[(token%4096)*2048+i%2048]));
            c[2*i]=entry.x; c[2*i+1]=entry.y;
)glsl";
inline constexpr char pool[] = R"glsl(
        float value=0.;
        int T=int(c[1]);
        for(int j=5;j<T;j++) value+=a[4096*j+i];
        b[i]=value*c[2];
)glsl";
}


