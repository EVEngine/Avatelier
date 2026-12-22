#pragma once
#include "quad_surface.hpp"
// Replayed before the broad phase. Lengths are millimetres, time is in seconds.
struct ElasticSkin
{
    VulkanNet::Buffer *output = nullptr;

    void record(VulkanNet &v, const Character &bind, VulkanNet::Buffer *animation, VulkanNet::Buffer *grid,bool shirt)
    {
        const int n = int(bind.positions.size());
        std::vector<std::vector<std::array<int, 2>>> fan(n);
        for (auto f : bind.triangles)
            for (int k = 0; k < 3; ++k)
                fan[f[k]].push_back({int(f[(k + 1) % 3]), int(f[(k + 2) % 3])});
        Vec material, edges;
        float height = float(bind.skeleton.at("head").world_mm.y / 882.);
        for (int i = 0; i < n; ++i)
        {
            auto [x, y, z] = bind.positions[i];
            float h = y / height;
            float thickness = std::clamp(bind.fat_mm[i], 0.f, 32.f);
            float soft = std::clamp((h - .07f) * 12.f, 0.f, 1.f) * std::clamp((.84f - h) * 18.f, 0.f, 1.f);
            if (std::abs(x) > .17f * height && h < .5f)
                soft = 0;
            // Signed distance in bind space. The pixel sampler resolves the edge
            // instead of assigning an entire triangle to the sleeve or neck.
            float neck = .832f - .035f * std::exp(-x * x / (.0035f * height * height));
            float sleeve = std::min(.702f - h, std::abs(x) / height - .114f);
            float top = shirt ? h-.82f : std::max({.505f - h, h - neck, sleeve});
            material.insert(material.end(), {float(edges.size() / 2), float(fan[i].size()), thickness, soft, x / height,
                                             h, z / height, top});
            for (auto [a, b] : fan[i])
                edges.insert(edges.end(), {float(a), float(b)});
        }
        auto *params = v.alloc(material.size(), material);
        auto *links = v.alloc(edges.size(), edges);
        auto *state = v.alloc(n * 20);
        output = v.alloc(22 * n, {}, false, true);
        std::string src = "#version 450\n#define N " + std::to_string(n) + "\n" + R"glsl(
layout(local_size_x=128) in;
struct Tissue {vec4 velocity,offset,drive,previous,normal;};
layout(std430,binding=0) buffer Pose {vec4 pose[];};
layout(std430,binding=1) readonly buffer Params {vec4 info[];};
layout(std430,binding=2) readonly buffer Links {vec2 fan[];};
layout(std430,binding=3) buffer History {Tissue tissue[];};
layout(std430,binding=4) writeonly buffer Vertex {float dst[];};
layout(std430,binding=5) buffer Feedback {int header[8]; int contact[];};

vec3 limited(vec3 x,float limit){return x*min(1.,limit/max(length(x),1e-6));}
void integrate(int i){
    int b=4*i;
    vec4 m=info[2*i];
    bool reset=pose[b].w>0.;
    bool enabled=pose[b+1].w>0.;
    vec3 speed=30.*(pose[b+2].xyz-pose[b].xyz);
    vec3 accel=reset ? vec3(0) : limited(30.*(speed-tissue[i].drive.xyz),45000.);
    vec3 vel=reset?vec3(0):tissue[i].velocity.xyz;
    vec3 d=reset?vec3(0):tissue[i].offset.xyz;
    vec3 normal=normalize(pose[b+3].xyz);
    float pressure=reset?0.:float(contact[i])/1024.;
    contact[i]=0;
    float support=1.-.55*exp(-pow(abs(info[2*i+1].y-.267)*38.,2.));
    float compliance=m.w*support*clamp(.30+m.z/22.,.30,1.);
    float omega=mix(45.,26.,compliance);
    vec3 goal=-normal*min(pressure,3.5)*compliance;
    // Implicit damped spring about the moving skinned rest pose.
    float dt=1./120.;
    for(int k=0;k<4;k++){
        vel=(vel+dt*(omega*omega*(goal-d)-.33*compliance*accel))/(1.+dt*omega*(1.28+dt*omega));
        d+=dt*vel;
    }
    d=limited(d,compliance*7.);
    tissue[i].velocity=vec4(enabled?limited(vel,280.):vec3(0),0);
    tissue[i].drive=vec4(speed,pressure);
    tissue[i].offset=vec4(enabled?d:vec3(0),0);
}
void relaxSurface(int i){
    int b=4*i;
    vec4 m=info[2*i];
    vec3 avg=vec3(0);
    for(int k=int(m.x);k<int(m.x+m.y);k++) avg+=tissue[int(fan[k].x)].offset.xyz;
    vec3 d=mix(tissue[i].offset.xyz,avg/max(m.y,1.),.38*m.w);
    if(pose[b].w==0.){
        pose[b].xyz=tissue[i].previous.xyz;
        pose[b+1].xyz=tissue[i].normal.xyz;
    }
    pose[b+2].xyz+=d;
    tissue[i].previous=vec4(pose[b+2].xyz,length(d));
}
void shade(int i){
    int b=4*i;
    vec3 pos=pose[b+2].xyz, n=normalize(pose[b+3].xyz), geom=vec3(0);
    vec4 m=info[2*i], rest=info[2*i+1];
    for(int k=int(m.x);k<int(m.x+m.y);k++){
        ivec2 pair=ivec2(fan[k]);
        geom+=cross(pose[4*pair.x+2].xyz-pos,pose[4*pair.y+2].xyz-pos);
    }
    if(dot(geom,n)>1e-5)n=normalize(mix(n,normalize(geom),.78));
    tissue[i].normal=vec4(n,0);
    pose[b+3].xyz=n;
    // Bind-space pigment, joint warmth and a subtle warm grazing-light tint.
    float warm=exp(-pow(abs(rest.y-.267)*42.,2.))+exp(-pow(abs(rest.y-.91)*44.,2.));
    float shade=1.-smoothstep(-.4,.35,dot(n,normalize(vec3(.65,.92,-.75))));
    vec3 skin=vec3(.62,.315,.197)*mix(.94,1.05,clamp(m.z/20.,0.,1.));
    skin*=vec3(1.+.08*warm+.12*shade,1.-.075*warm,1.-.05*warm);
    skin*=1.+.017*sin(197.*rest.x+53.*rest.y)*sin(177.*rest.z-93.*rest.y);
    vec3 color=mix(vec3(1.),skin/vec3(.62,.315,.197),smoothstep(-.009,.009,rest.w));
    int base=22*i;
    for(int k=0;k<22;k++)dst[base+k]=0.;
    for(int k=0;k<3;k++){
        dst[base+k]=.001*pos[k];
        dst[base+3+k]=n[k];
        dst[base+14+k]=color[k];
    }
    dst[base+6]=.5+rest.w*2.5;
    dst[base+7]=.5+rest.x*1.35+rest.z*.45+.03*sin(35.*rest.y);
    dst[base+17]=1.;
    if(any(isnan(pos))||any(isinf(pos))||any(isnan(n)))atomicOr(header[0],32);
    atomicMax(header[7],int(tissue[i].previous.w*1000.));
}
)glsl";
        vk::MemoryBarrier reuse(vk::AccessFlagBits::eVertexAttributeRead | vk::AccessFlagBits::eShaderWrite,
                                vk::AccessFlagBits::eShaderRead | vk::AccessFlagBits::eShaderWrite);
        v.cmd.pipelineBarrier(vk::PipelineStageFlagBits::eVertexInput | vk::PipelineStageFlagBits::eComputeShader,
                              vk::PipelineStageFlagBits::eComputeShader, {}, reuse, {}, {});
        for (auto stage : {"integrate", "relaxSurface", "shade"})
            v.dispatch(src + "\nvoid main(){int i=int(gl_GlobalInvocationID.x); if(i<N)" + stage + "(i);}",
                       {animation, params, links, state, output, grid}, (n + 127) / 128);
        QuadSurface::ready(v);
    }
};
