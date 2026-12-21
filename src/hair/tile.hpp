#pragma once
#include <string>
#include <map>

namespace hairdeck
{
// OnnxCompute provides GLSL, not operator metadata. Match the complete EVEngine
// kernel, including strides and broadcasts. Unknown variants use the original.
struct Tile
{
    unsigned m, n, k, batches;
    bool leftBatch, rightBatch, bias;

    std::string signature() const
    {
        using std::to_string;
        std::string s = "#version 450\nlayout(local_size_x=64)in;\n";
        for (unsigned i = 0; i < (bias ? 3u : 2u); ++i)
        {
            auto id = to_string(i);
            s += "layout(std430,binding=" + id + ")readonly buffer B" + id + "{float x" + id + "[];};\n";
        }
        s += "layout(std430,binding=" + to_string(bias ? 3 : 2) +
             ")writeonly buffer Y{float y[];};\n"
             "void main(){uint i=gl_GlobalInvocationID.x;if(i>=" +
             to_string(m * n * batches) + "u)return;";
        auto N = to_string(n), K = to_string(k);
        if (bias)
            return s + "uint r=i/" + N + "u,c=i%" + N + "u;precise float v=0.0;for(uint j=0u;j<" + K +
                   "u;++j)v+=x0[r*" + K + "u+j*1u]*x1[j*" + N +
                   "u+c*1u];y[i]=(1.000000000e+00)*v+(1.000000000e+00)*x2[0u+(i/1u%" + N + "u)*1u];}";
        auto index = "0u+(batch/1u%" + to_string(batches) + "u)*1u";
        return s + "uint batch=i/" + to_string(m * n) + "u,r=i/" + N + "u%" + to_string(m) + "u,c=i%" + N +
               "u;precise float v=0.0;for(uint j=0;j<" + K + "u;++j)v+=x0[(" + (leftBatch ? index : "0u") +
               ")*" + to_string(m * k) + "u+r*" + K + "u+j]*x1[(" + (rightBatch ? index : "0u") + ")*" +
               to_string(k * n) + "u+j*" + N + "u+c];y[i]=v;}";
    }

    std::string shader() const
    {
        using std::to_string;
        return "#version 450\n#define M " + to_string(m) + "u\n#define N " + to_string(n) + "u\n#define K " +
               to_string(k) + "u\n#define AS " + to_string(leftBatch ? m * k : 0) + "u\n#define BS " +
               to_string(rightBatch ? n * k : 0) + "u\n#define BIAS " + to_string(bias) + R"(
layout(local_size_x=16,local_size_y=16) in;
layout(std430,binding=0) readonly buffer A{vec4 a[];};
layout(std430,binding=1) readonly buffer B{vec4 b[];};
#if BIAS
layout(std430,binding=2) readonly buffer C{vec4 bias[];};
layout(std430,binding=3) writeonly buffer Y{vec4 y[];};
#else
layout(std430,binding=2) writeonly buffer Y{vec4 y[];};
#endif
// 256 lanes load two 64x16 tiles using contiguous 16-byte reads.
// Each lane owns four rows of four columns. Padding staggers LDS banks.
shared vec4 left[64][5];
shared vec4 right[16][16];
void main() {
    uint x=gl_LocalInvocationID.x, r=gl_LocalInvocationID.y;
    uint tx=gl_WorkGroupID.x*16u, ty=gl_WorkGroupID.y*64u, h=gl_WorkGroupID.z;
    uint row=gl_LocalInvocationIndex/4u, col=gl_LocalInvocationIndex%4u;
    precise vec4 v0=vec4(0),v1=vec4(0),v2=vec4(0),v3=vec4(0);
    for(uint p=0;p<K;p+=16u) {
        left[row][col]=a[(h*AS+(ty+row)*K+p)/4u+col];
        right[r][x]=b[(h*BS+(p+r)*N)/4u+tx+x];
        barrier();
        for(uint j=0;j<16;++j) {
            vec4 w=right[j][x];
            v0+=left[r][j/4][j%4]*w;
            v1+=left[r+16][j/4][j%4]*w;
            v2+=left[r+32][j/4][j%4]*w;
            v3+=left[r+48][j/4][j%4]*w;
        }
        barrier();
    }
#if BIAS
    vec4 offset=bias[tx+x];
    v0+=offset; v1+=offset; v2+=offset; v3+=offset;
#endif
    uint pos=(h*M+ty+r)*(N/4u)+tx+x;
    y[pos]=v0; y[pos+4u*N]=v1; y[pos+8u*N]=v2; y[pos+12u*N]=v3;
}
)";
    }
};

inline const Tile *lookupTile(const std::string &source)
{
    static const auto variants = [] {
        std::map<std::string, Tile> result;
        for (Tile t :
             {Tile{192, 3072, 768, 1, false, false, true}, Tile{192, 768, 3072, 1, false, false, true},
              Tile{192, 3072, 768, 1, false, false, false}, Tile{192, 768, 3072, 1, false, false, false},
              Tile{192, 64, 768, 12, false, true, false}, Tile{64, 192, 768, 12, true, false, false},
              Tile{192, 192, 64, 12, true, true, false}, Tile{192, 64, 192, 12, true, true, false},
              Tile{192, 768, 64, 12, true, true, false}})
            result.emplace(t.signature(), t);
        return result;
    }();
    auto it = variants.find(source);
    return it == variants.end() ? nullptr : &it->second;
}
} // namespace hairdeck
