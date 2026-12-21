#pragma once
namespace km::glsl {
// One compute subgroup owns a 32 x 32 tile. Accumulate and apply the epilogue in FP32.
inline constexpr char cooperative[] = R"glsl(
#version 460
#extension GL_KHR_cooperative_matrix : require
#extension GL_KHR_memory_scope_semantics : require
#extension GL_EXT_shader_explicit_arithmetic_types_float16 : require
#extension GL_EXT_shader_16bit_storage : require
layout(local_size_x=SUBGROUP) in;
layout(binding=0) readonly buffer X {float16_t x[];};
layout(binding=1) readonly buffer W {float16_t w[];};
layout(binding=2) readonly buffer Bias {float bias[];};
DIMS
#if D_WIDTH == 2048 || (D_WIDTH == 3072 && defined(TILED_ATTN))
layout(binding=3) writeonly buffer Y {float16_t y[];};
#else
layout(binding=3) writeonly buffer Y {float y[];};
#endif
shared float tile[1024];
void main(){
    uint row=gl_WorkGroupID.x*32, col=gl_WorkGroupID.y*32;
    coopmat<float, gl_ScopeSubgroup,16,16,gl_MatrixUseAccumulator> acc[4];
    for(int a=0;a<4;a++) acc[a]=coopmat<float, gl_ScopeSubgroup,16,16,gl_MatrixUseAccumulator>(0.);
    // Preload 2 consecutive K tiles before the dependent FP32 accumulation.
    for(uint k=0;k<K;k+=32){
        coopmat<float16_t,gl_ScopeSubgroup,16,16,gl_MatrixUseA> lhs[4];
        coopmat<float16_t,gl_ScopeSubgroup,16,16,gl_MatrixUseB> rhs[4];
        for(uint u=0;u<2;u++){
            uint offset=k+u*16;
            for(uint i=0;i<2;i++)coopMatLoad(lhs[u*2+i],x,(row+i*16)*K+offset,K,gl_CooperativeMatrixLayoutRowMajor);
            for(uint j=0;j<2;j++)
                coopMatLoad(rhs[u*2+j],w,col*K+offset*32+j*256,16,gl_CooperativeMatrixLayoutColumnMajor);
        }
        for(int u=0;u<2;u++)for(int j=0;j<2;j++)
            for(int i=0;i<2;i++)acc[i*2+j]=coopMatMulAdd(lhs[u*2+i],rhs[u*2+j],acc[i*2+j]);
    }
    for(uint i=0;i<2;i++)for(uint j=0;j<2;j++)
        coopMatStore(acc[i*2+j],tile,i*16*32+j*16,32,gl_CooperativeMatrixLayoutRowMajor);
    barrier();
    for(uint i=gl_LocalInvocationIndex;i<1024;i+=gl_WorkGroupSize.x){
        uint r=row+i/32, c=col+i%32;
        float v=tile[i]+bias[c];
        ACTIVATE
        if(r>=M)continue;
#if D_WIDTH == 3072 && defined(TILED_ATTN)
        uint group=(r/N)*8+(c%1024)/128;
        y[((group*3+c/1024)*P+r%N)*128+c%128]=float16_t(v);
#elif D_WIDTH == 3072
        // Q and V are row-major. K is transposed for contiguous attention reads.
        uint dest=c<1024 ? r*1024+c : c<2048 ? c*M+r : (2*M+r)*1024+c-2048;
        y[dest]=v;
#elif D_WIDTH == 2048
        y[r*D+c]=float16_t(v);
#else
        y[r*D+c]=v;
#endif
    }
}
)glsl";

// Text weights use the same column-major 16x16 tiles as the motion layers.
inline constexpr char textProjection[] = R"glsl(
#version 460
#extension GL_KHR_cooperative_matrix : require
#extension GL_KHR_memory_scope_semantics : require
#extension GL_EXT_shader_explicit_arithmetic_types_float16 : require
#extension GL_EXT_shader_16bit_storage : require
layout(local_size_x=SUBGROUP) in;
layout(binding=0) readonly buffer X {float16_t x[];};
layout(binding=1) readonly buffer W {float16_t w[];};
layout(binding=2) writeonly buffer Y {float y[];};
DIMS
void main(){
    uint row=gl_WorkGroupID.y*16, col=gl_WorkGroupID.x*32;
    coopmat<float, gl_ScopeSubgroup,16,16,gl_MatrixUseAccumulator> acc[2];
    for(int a=0;a<2;a++) acc[a]=coopmat<float, gl_ScopeSubgroup,16,16,gl_MatrixUseAccumulator>(0.);
    // Preload 4 consecutive K tiles before the dependent FP32 accumulation.
    for(uint k=0;k<K;k+=64){
        coopmat<float16_t,gl_ScopeSubgroup,16,16,gl_MatrixUseA> lhs[4];
        coopmat<float16_t,gl_ScopeSubgroup,16,16,gl_MatrixUseB> rhs[8];
        for(uint u=0;u<4;u++){
            uint offset=k+u*16;
            coopMatLoad(lhs[u],x,row*K+offset,K,gl_CooperativeMatrixLayoutRowMajor);
            for(uint j=0;j<2;j++)
                coopMatLoad(rhs[u*2+j],w,col*K+offset*32+j*256,16,gl_CooperativeMatrixLayoutColumnMajor);
        }
        for(int u=0;u<4;u++)for(int j=0;j<2;j++)
            acc[j]=coopMatMulAdd(lhs[u],rhs[u*2+j],acc[j]);
    }
    for(uint j=0;j<2;j++)
        coopMatStore(acc[j],y,row*D+col+j*16,D,gl_CooperativeMatrixLayoutRowMajor);
}
)glsl";
// Reuse one normalized input tile for both SwiGLU projections. Keep
// both FP32 results local until the gated value is rounded to FP16.
inline constexpr char gatedProjection[] = R"glsl(
#version 460
#extension GL_KHR_cooperative_matrix : require
#extension GL_KHR_memory_scope_semantics : require
#extension GL_EXT_shader_explicit_arithmetic_types_float16 : require
#extension GL_EXT_shader_16bit_storage : require
layout(local_size_x=SUBGROUP) in;
layout(binding=0) readonly buffer X {float16_t x[];};
layout(binding=1) readonly buffer G {float16_t gate[];};
layout(binding=2) readonly buffer U {float16_t up[];};
layout(binding=3) writeonly buffer Y {float16_t y[];};
const uint K=4096, D=14336;
const uint R=ROW_TILES;
shared float tile[1024*R];
const uint UCOUNT=4/R;
void main(){
    uint row=gl_WorkGroupID.y*16*R, col=gl_WorkGroupID.x*32;
    coopmat<float,gl_ScopeSubgroup,16,16,gl_MatrixUseAccumulator> acc[4*R];
    for(uint i=0;i<4*R;i++) acc[i]=coopmat<float,gl_ScopeSubgroup,16,16,gl_MatrixUseAccumulator>(0.);
    for(uint k=0;k<K;k+=16*UCOUNT){
        coopmat<float16_t,gl_ScopeSubgroup,16,16,gl_MatrixUseA> lhs[4];
        coopmat<float16_t,gl_ScopeSubgroup,16,16,gl_MatrixUseB> rhs[4*UCOUNT];
        for(uint u=0;u<UCOUNT;u++){
            uint offset=k+u*16;
            for(uint i=0;i<R;i++)
                coopMatLoad(lhs[u*R+i],x,(row+i*16)*K+offset,K,gl_CooperativeMatrixLayoutRowMajor);
            for(uint j=0;j<2;j++){
                uint base=col*K+offset*32+j*256;
                coopMatLoad(rhs[u*4+j],gate,base,16,gl_CooperativeMatrixLayoutColumnMajor);
                coopMatLoad(rhs[u*4+j+2],up,base,16,gl_CooperativeMatrixLayoutColumnMajor);
            }
        }
        for(uint u=0;u<UCOUNT;u++)for(uint i=0;i<R;i++)for(uint j=0;j<4;j++)
            acc[i*4+j]=coopMatMulAdd(lhs[u*R+i],rhs[u*4+j],acc[i*4+j]);
    }
    for(uint j=0;j<4*R;j++)
        coopMatStore(acc[j],tile,(j/2)*512+(j%2)*16,32,gl_CooperativeMatrixLayoutRowMajor);
    barrier();
    for(uint i=gl_LocalInvocationIndex;i<512*R;i+=gl_WorkGroupSize.x){
        uint index=i+(i/512)*512;
        float v=tile[index];
        y[(row+i/32)*D+col+i%32]=float16_t(v*tile[index+512]/(1.+exp(-v)));
    }
}
)glsl";
// One subgroup computes 16 queries of one head. Zero-padded K/V rows
// stay in their own sequence. Only valid scores enter the softmax.
inline constexpr char tiledAttention[] = R"glsl(
#version 460
#extension GL_KHR_cooperative_matrix : require
#extension GL_KHR_memory_scope_semantics : require
#extension GL_EXT_shader_explicit_arithmetic_types_float16 : require
#extension GL_EXT_shader_16bit_storage : require
layout(local_size_x=SUBGROUP) in;
layout(binding=0) readonly buffer QKV {float16_t data[];};
layout(binding=1) writeonly buffer Y {float16_t y[];};
DIMS
const uint L=gl_WorkGroupSize.x/16;
shared float scratch[16*max(128,P)], reduction[gl_WorkGroupSize.x];
shared float16_t probability[16*P];
void main(){
    uint lane=gl_LocalInvocationIndex, row=lane/L, part=lane%L;
    uint group=gl_WorkGroupID.y, start=gl_WorkGroupID.x*16;
    uint base=group*3*P*128;
    coopmat<float16_t,gl_ScopeSubgroup,16,16,gl_MatrixUseA> q[8];
    coopmat<float16_t,gl_ScopeSubgroup,16,16,gl_MatrixUseB> rhs;
    for(uint k=0;k<8;k++)
        coopMatLoad(q[k],data,base+start*128+k*16,128,gl_CooperativeMatrixLayoutRowMajor);
    for(uint col=0;col<P;col+=16){
        coopmat<float,gl_ScopeSubgroup,16,16,gl_MatrixUseAccumulator> score =
            coopmat<float,gl_ScopeSubgroup,16,16,gl_MatrixUseAccumulator>(0.);
        for(uint k=0;k<8;k++){
            coopMatLoad(rhs,data,base+(P+col)*128+k*16,128,gl_CooperativeMatrixLayoutColumnMajor);
            score=coopMatMulAdd(q[k],rhs,score);
        }
        coopMatStore(score,scratch,col,P,gl_CooperativeMatrixLayoutRowMajor);
    }
    barrier();
    float peak=-3.4e38;
    for(uint j=part;j<N;j+=L) peak=max(peak,scratch[row*P+j]);
    reduction[lane]=peak;
    barrier();
    for(uint j=0;j<L;j++) peak=max(peak,reduction[row*L+j]);
    barrier();
    float sum=0.;
    for(uint j=part;j<P;j+=L){
        float s=j<N?exp((scratch[row*P+j]-peak)*0.08838834765):0.;
        scratch[row*P+j]=s;
        sum+=s;
    }
    reduction[lane]=sum;
    barrier();
    sum=0.;
    for(uint j=0;j<L;j++) sum+=reduction[row*L+j];
    for(uint j=part;j<P;j+=L) probability[row*P+j]=float16_t(scratch[row*P+j]/sum);
    barrier();
    coopmat<float,gl_ScopeSubgroup,16,16,gl_MatrixUseAccumulator> acc[8];
    for(int j=0;j<8;j++)acc[j]=coopmat<float,gl_ScopeSubgroup,16,16,gl_MatrixUseAccumulator>(0.);
    for(uint k=0;k<P;k+=16){
        coopmat<float16_t,gl_ScopeSubgroup,16,16,gl_MatrixUseA> a;
        coopMatLoad(a,probability,k,P,gl_CooperativeMatrixLayoutRowMajor);
        for(uint j=0;j<8;j++){
            coopMatLoad(rhs,data,base+(2*P+k)*128+j*16,128,gl_CooperativeMatrixLayoutRowMajor);
            acc[j]=coopMatMulAdd(a,rhs,acc[j]);
        }
    }
    for(uint j=0;j<8;j++)coopMatStore(acc[j],scratch,j*16,128,gl_CooperativeMatrixLayoutRowMajor);
    barrier();
    for(uint i=lane;i<2048;i+=gl_WorkGroupSize.x){
        uint r=start+i/128;
        if(r<N)y[(group/8*N+r)*1024+(group%8)*128+i%128]=float16_t(scratch[i]);
    }
}
)glsl";
}
