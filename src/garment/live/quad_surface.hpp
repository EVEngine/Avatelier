#pragma once

// Regular, sewn cylindrical panels are tensor-product Catmull-Clark patches.
// Recover their lattice from oriented quad pairs, independent of particle
// numbering.
struct QuadSurface
{
    static constexpr int rate = 4;
    int cols = 0, rows = 0, count = 0;
    Vec lattice;
    // Optional per-particle atlas for the Studio paint layer. The live viewer
    // leaves this disabled, retaining its original vertex colors.
    int atlasOffset = -1;
    void attachAtlas(const std::vector<std::array<float,2>>& uv)
    {
        atlasOffset = int(lattice.size());
        for (int i=0;i<count;i++){
            auto st=uv.at(size_t(lattice[9*i+5]));
            lattice.push_back(st[0]);lattice.push_back(st[1]);
        }
    }
    VulkanNet::Buffer *output = nullptr;
    size_t job = 0;

    void panelLayout(SurfaceMesh &mesh, const Garment &g)
    {
        count = int(g.positions_mm.size());
        mesh.xyz.resize(3 * count);
        mesh.normals.resize(3 * count);
        std::vector<std::vector<std::array<int, 2>>> fan(count);
        std::vector<int> partner(count, -1), cap(count, -1);
        for (auto &s : g.seams)
            for (size_t j = 0; j < s.particles.size(); j++)
            {
                int a = s.particles[j], b = s.partners[j];
                auto &mates = s.attachment ? cap : partner;
                mates[a] = b;
                mates[b] = a;
            }
        // Decorative vertices follow a simulated particle and its local surface normal.
        // They add no masses or contacts to the solver.
        struct Trim
        {
            int source;
            float dye = 0, dx = 0, dy = 0, lift = 0;
        };
        std::vector<Trim> trim;
        for (int i = 0; i < count; i++)
            trim.push_back({i});
        std::map<std::string, double> widths, heights;
        for (auto &f : g.faces)
            for (int k : f.corners)
            {
                widths[f.panel] = std::max(widths[f.panel], g.flat_mm[k][0]);
                heights[f.panel] = std::max(heights[f.panel], g.flat_mm[k][1]);
            }
        bool suit = heights["left"] >= 680, split = heights["left"] > 0;
        bool hoodie = widths.contains("hood"), skirt = widths.contains("skirtF");
        std::set<int> decorated;
        std::map<int, std::pair<double, int>> lapels[3];
        auto triangle = [&](int a, int b, int c) {
            for (int i : {a, b, c, c, b, a})
                mesh.indices.push_back(i);
        };
        for (auto &f : g.faces)
        {
            auto v = f.vertices;
            auto &id = f.panel;
            bool sleeve = id == "LF" || id == "LB" || id == "RF" || id == "RB";
            mesh.indices.insert(mesh.indices.end(), v.begin(), v.end());
            for (int j = 0; j < 3; j++)
            {
                int i = v[j];
                fan[i].push_back({v[(j + 1) % 3], v[(j + 2) % 3]});
                if (!decorated.insert(i).second)
                    continue;
                auto flat = g.flat_mm[f.corners[j]];
                double x = flat[0], y = flat[1];
                if (!g.inner_support.empty() && i < int(g.inner_support.size()))
                {
                    x /= 1.045;
                    y = std::round(y / (sleeve ? 1.10 : 1.025));
                }
                if (sleeve)
                {
                    double width = widths[id] / (g.inner_support.empty() ? 1. : 1.045);
                    double cuff = id[0] == 'L' ? x : width - x;
                    if (!split && !skirt && !hoodie)
                        trim[i].dye = 1;
                    else if (cuff <= 40)
                        trim[i].dye = hoodie ? 3 : 2;
                }
                if (id == "lining")
                    trim[i].dye = 5;
                if (id == "pocket" || id == "hood")
                    trim[i].dye = 4;
                if (hoodie && (id == "front" || id == "back") && y < 60)
                    trim[i].dye = 3;
                if (skirt && (id.starts_with("skirt") ? y >= 520 : (id == "front" || id == "back") && y <= 20))
                    trim[i].dye = 3;
                if (id == "shirt_left" && y <= 540)
                {
                    auto &rows = lapels[2];
                    if (!rows.contains(int(y)) || rows[int(y)].first > 260 - x)
                        rows[int(y)] = {260 - x, i};
                }
                if (id != "left" && id != "right")
                    continue;
                bool left = id == "left";
                double edge = left ? 260 - x : x;
                if (edge < 22)
                    trim[i].dye = 2;
                float sign = left ? -1.f : 1.f;
                if (y == (suit ? 680 : 620) - 80 && std::abs(edge - 100) < 3)
                {
                    int start = int(trim.size());
                    trim.push_back({i, 5, 0, 36, 9});
                    trim.push_back({i, 5, sign * 55, -12, 12});
                    trim.push_back({i, 5, -sign * 38, -82, 28});
                    trim.push_back({i, 5, -sign * 68, -8, 20});
                    triangle(start, start + 1, start + 2);
                    triangle(start, start + 2, start + 3);
                }
                if ((suit && y >= 280 && y <= 600) || (!suit && left && y <= 540))
                {
                    auto &rows = lapels[left ? 0 : 1];
                    if (!rows.contains(int(y)) || rows[int(y)].first > edge)
                        rows[int(y)] = {edge, i};
                }
            }
        }
        // A facing strip rides the curved opening from the button to the collar.
        for (int side = 0; side < 3; side++)
        {
            int previous = -1;
            for (auto &[y, anchor] : lapels[side])
            {
                float width = y <= 540 ? (y - 280) * .24f : (600 - y) * .72f;
                int now = int(trim.size());
                if (suit && side < 2)
                {
                    trim.push_back({anchor.second, 3, 0, 0, 5});
                    trim.push_back({anchor.second, 3, side ? width : -width, 0, 14});
                }
                else
                {
                    trim.push_back({anchor.second, 2, -10, 0, 3});
                    trim.push_back({anchor.second, 2, 32, 0, 4});
                }
                if (previous >= 0)
                {
                    triangle(previous, previous + 1, now);
                    triangle(now, previous + 1, now + 1);
                }
                previous = now;
            }
        }
        for (auto &seam : g.seams)
        {
            if (!seam.a.starts_with("button"))
                continue;
            int i = seam.particles.front(), start = int(trim.size());
            trim.push_back({i, 6, 0, 0, 9});
            for (int k = 0; k < 12; k++)
            {
                float a = k * 6.2831853f / 12.f;
                trim.push_back({i, 6, 8 * std::cos(a), 8 * std::sin(a), 6});
                triangle(start, start + 1 + k, start + 1 + (k + 1) % 12);
            }
        }
        count = int(trim.size());
        mesh.xyz.resize(3 * count);
        mesh.normals.resize(3 * count);
        lattice.resize(count * 9);
        for (int i = 0; i < count; i++)
        {
            auto t = trim[i];
            auto row = lattice.data() + 9 * i;
            row[0] = float(lattice.size());
            row[1] = float(fan[t.source].size());
            row[2] = float(partner[t.source]);
            row[3] = float(cap[t.source]);
            row[4] = t.dye;
            if (!g.inner_support.empty())
                row[4] += t.source < int(g.inner_support.size()) ? 10.f : 20.f;
            row[5] = float(t.source);
            row[6] = t.dx;
            row[7] = t.dy;
            row[8] = t.lift;
            for (auto [a, b] : fan[t.source])
                lattice.insert(lattice.end(), {float(a), float(b)});
        }
    }
    void panelStream(VulkanNet &v, VulkanNet::Buffer *particles, VulkanNet::Buffer *table)
    {
        v.dispatch("#version 450\n#define N " + std::to_string(count) + "\n#define ATLAS " + std::to_string(atlasOffset) + "\n" + R"glsl(
layout(local_size_x=128) in;
layout(std430,binding=0) readonly buffer Particles {vec4 state[];};
layout(std430,binding=1) readonly buffer Fan {float data[];};
layout(std430,binding=2) writeonly buffer Result {float dst[];};
vec3 point(int i){return state[8*i].xyz;}
vec3 summed(int i){
    vec3 n=vec3(0),x=point(i);
    int start=int(data[9*i]),num=int(data[9*i+1]);
    for(int k=0;k<num;k++){
        int a=int(data[start+2*k]),b=int(data[start+2*k+1]);
        n+=cross(point(a)-x,point(b)-x);
    }
    return n;
}
void main(){
    int i=int(gl_GlobalInvocationID.x);if(i>=N)return;
    int src=int(data[9*i+5]);vec3 x=point(src),n=summed(src);
    int j=int(data[9*i+2]);
    if(j>=0)n+=summed(j)*(.65*(1.-smoothstep(.1,3.,distance(x,point(j)))));
    j=int(data[9*i+3]);
    if(j>=0)n+=summed(j)*(.65*(1.-smoothstep(.1,3.,distance(x,point(j)))));
    n=dot(n,n)>1.e-9?normalize(n):vec3(0,1,0);
    int base=22*i;
    for(int k=0;k<22;k++)dst[base+k]=k>=14&&k<18?1.:0.;
#if ATLAS >= 0
    dst[base+6]=data[ATLAS+2*i];
    dst[base+7]=data[ATLAS+2*i+1];
#endif
    int dye=int(data[9*i+4]);
    int garment=dye/10;dye%=10;
    vec3 tint=vec3(1.);
    if(dye==1)tint=vec3(.30,.14,.33);
    if(dye==2)tint=vec3(.61,.68,.8);
    if(dye==3)tint=vec3(.4,.4,.46);
    if(dye==4)tint=vec3(.78,.66,.58);
    if(dye==5)tint=vec3(1.65,1.55,1.4);
    if(dye==6)tint=vec3(.11,.12,.15);
    if(garment==1)tint*=vec3(.075,.125,.205);
    if(garment==2)tint*=vec3(.73,.79,.85);
    if(data[9*i+8]>0.){
        vec3 u=cross(vec3(0,1,0),n);
        u=dot(u,u)>1e-6?normalize(u):vec3(1,0,0);
        x+=data[9*i+6]*u+data[9*i+7]*cross(n,u)+data[9*i+8]*n;
    }
    // Local ambient occlusion from inward curvature of the simulated fan.
    // Coplanar faces and convex ridges do not contribute.
    int fanStart=int(data[9*i]),degree=int(data[9*i+1]);
    float occlusion=0.;
    for(int k=0;k<degree;k++){
        vec3 edge=point(int(data[fanStart+2*k]))-point(src);
        occlusion+=max(0.,dot(n,edge)/max(1.e-5,length(edge))-.025);
    }
    if(dye<5)tint*=1.-min(.32,2.2*occlusion/max(1.,float(degree)));
    for(int k=0;k<3;k++)dst[base+14+k]=tint[k];
    for(int k=0;k<3;k++){dst[base+k]=.001*x[k];dst[base+3+k]=n[k];}
}
)glsl",
                   {particles, table, output}, (count + 127) / 128);
        ready(v);
    }

    QuadSurface(SurfaceMesh &mesh, const Garment &g)
    {
        if (!g.seams.empty() && !g.seams.front().partners.empty())
        {
            panelLayout(mesh, g);
            return;
        }
        int n = int(g.positions_mm.size());
        std::vector<int> right(n, -1), up(n, -1);
        std::vector<bool> bottom(n, true);
        auto check = [](bool ok) {
            if (!ok)
                throw std::runtime_error("live subdivision requires a regular closed skirt grid");
        };
        auto link = [&](int &slot, int id) {
            check(slot == -1 || slot == id);
            slot = id;
        };
        check(g.faces.size() % 2 == 0);
        for (size_t i = 0; i < g.faces.size(); i += 2)
        {
            auto [a, b, c] = g.faces[i].vertices;
            auto [x, y, d] = g.faces[i + 1].vertices;
            check(a == x && c == y);
            link(right[a], b);
            link(right[d], c);
            link(up[a], d);
            link(up[b], c);
            bottom[c] = bottom[d] = false;
        }
        std::set<std::pair<int, int>> folds;
        for (auto &f : g.folds)
            folds.emplace(f.ids[0], f.ids[1]);
        std::vector<bool> seen(n);
        int start = int(std::find(bottom.begin(), bottom.end(), true) - bottom.begin());
        check(start < n);
        std::vector<int> previous;
        while (start != -1)
        {
            int v = start;
            std::vector<int> ring;
            do
            {
                check(v >= 0 && !seen[v]);
                seen[v] = true;
                int k = int(ring.size());
                if (rows)
                    check(k < cols && up[previous[k]] == v);
                bool marked = folds.contains({v, up[v]}) || (rows && folds.contains({previous[k], v}));
                lattice.push_back(float(v));
                lattice.push_back(marked ? std::clamp(float(g.crease_nmm) / 8.f, 0.f, 1.f) : 0.f);
                ring.push_back(v);
                v = right[v];
            } while (v != start);
            if (!rows)
                cols = int(ring.size());
            check(cols >= 3 && int(ring.size()) == cols);
            previous = std::move(ring);
            ++rows;
            start = up[start];
        }
        check(rows * cols == n && 2 * cols * (rows - 1) == int(g.faces.size()));
        // Duplicate only the column endpoints for independent one-sided crease
        // tangents.
        int stride = cols * (rate + 1);
        count = stride * ((rows - 1) * rate + 1);
        mesh.xyz.resize(3 * count);
        mesh.normals.resize(3 * count);
        for (int j = 0; j < (rows - 1) * rate; j++)
            for (int i = 0; i < stride; i++)
                if (i % (rate + 1) != rate)
                {
                    uint32_t a = j * stride + i, d = a + stride;
                    mesh.indices.insert(mesh.indices.end(), {a, a + 1, d + 1, a, d + 1, d});
                }
        std::cout << "render_quads " << mesh.indices.size() / 6 << " render_vertices " << count << std::endl;
    }

    void record(VulkanNet &v, VulkanNet::Buffer *particles)
    {
        job = v.jobs.size();
        output = v.alloc((v.shared ? 22 : 6) * count, {}, !v.shared, v.shared);
        auto *table = v.alloc(lattice.size(), lattice);
        std::string code = "#version 450\n#define W " + std::to_string(cols) + "\n#define H " + std::to_string(rows) +
                           "\n#define R " + std::to_string(rate) + "\n#define N " + std::to_string(count) + "\n";
        if (v.shared)
        {
            code += "#define DIRECT_VERTEX 1\n";
            // Prior shadow and color draws must finish fetching before replacing the stream.
            vk::MemoryBarrier reuse(vk::AccessFlagBits::eVertexAttributeRead, vk::AccessFlagBits::eShaderWrite);
            v.cmd.pipelineBarrier(vk::PipelineStageFlagBits::eVertexInput, vk::PipelineStageFlagBits::eComputeShader,
                                  {}, reuse, {}, {});
        }
        if (!cols)
        {
            panelStream(v, particles, table);
            return;
        }
        v.dispatch(code + R"glsl(
layout(local_size_x=128) in;
layout(std430,binding=0) readonly buffer Particles {vec4 state[];};
layout(std430,binding=1) readonly buffer Grid {vec2 grid[];};
layout(std430,binding=2) writeonly buffer Result {float dst[];};
vec4 point(int x,int y){
    vec2 entry=grid[y*W+(x+W)%W];
    return vec4(state[8*int(entry.x)].xyz,entry.y);
}
vec4 basis(float t){
    float s=1.-t;
    return vec4(s*s*s,4.-6.*t*t+3.*t*t*t,4.-6.*s*s+3.*s*s*s,t*t*t)/6.;
}
vec4 derivative(float t){
    float s=1.-t;
    return vec4(-s*s,3.*t*t-4.*t,4.*s-3.*s*s,t*t)*.5;
}
// Smooth shallow bends. For pressed pleats blend towards a one-sided
// extrapolated control point, keeping both sides on the same curve.
float sharp(vec3 a,vec3 b,float weight){
    float cosine=dot(a,b)*inversesqrt(max(dot(a,a)*dot(b,b),1e-12));
    return weight*(1.-smoothstep(.5,.966,cosine));
}
void main(){
    int id=int(gl_GlobalInvocationID.x);
    if(id>=N)return;
    int x=(id/(R+1))%W, row=id/((R+1)*W), y=min(row/R,H-2);
    float u=float(id%(R+1))/float(R), t=float(row-y*R)/float(R);
    vec4 bu=basis(u), du=derivative(u), bv=basis(t), dv=derivative(t);
    // Linear extension through hem and waistband boundary controls.
    if(y==0){
        bv.yz+=bv.x*vec2(2,-1);dv.yz+=dv.x*vec2(2,-1);bv.x=dv.x=0.;
    }
    if(y==H-2){
        bv.zy+=bv.w*vec2(2,-1);dv.zy+=dv.w*vec2(2,-1);bv.w=dv.w=0.;
    }
    vec3 p=vec3(0),pu=vec3(0),pv=vec3(0);
    for(int j=0;j<4;j++){
        int k=clamp(y+j-1,0,H-1);
        vec3 a=point(x-1,k).xyz,d=point(x+2,k).xyz;
        vec4 b=point(x,k),c=point(x+1,k);
        vec3 edge=c.xyz-b.xyz;
        a=mix(a,b.xyz-edge,sharp(b.xyz-a,edge,b.w));
        d=mix(d,c.xyz+edge,sharp(edge,d-c.xyz,c.w));
        mat4x3 m=mat4x3(a,b.xyz,c.xyz,d);
        p+=(m*bu)*bv[j]; pu+=(m*du)*bv[j]; pv+=(m*bu)*dv[j];
    }
    vec3 n=cross(pu,pv);
    n=dot(n,n)>1e-12 ? normalize(n) : vec3(0,1,0);
#ifdef DIRECT_VERTEX
    // EVEngine MeshVertex. Layout checked by host.cpp at compile time.
    int base=22*id;
    for(int k=0;k<3;k++){
        dst[base+k]=.001*p[k];
        dst[base+3+k]=n[k];
    }
    for(int k=6;k<22;k++) dst[base+k]=(k>=14 && k<18)?1.:0.;
#else
    for(int k=0;k<3;k++){
        dst[3*id+k]=.001*p[k];
        dst[3*N+3*id+k]=n[k];
    }
#endif
}
)glsl",
                   {particles, table, output}, (count + 127) / 128);
        if (v.shared)
            ready(v);
    }
    static void ready(VulkanNet &v)
    {
        vk::MemoryBarrier visible(vk::AccessFlagBits::eShaderWrite, vk::AccessFlagBits::eVertexAttributeRead);
        v.cmd.pipelineBarrier(vk::PipelineStageFlagBits::eComputeShader, vk::PipelineStageFlagBits::eVertexInput, {},
                              visible, {}, {});
    }
    void read(VulkanNet &v, SurfaceMesh &mesh)
    {
        auto *ptr = static_cast<const float *>(v.device->mapMemory(*output->memory, 0, output->bytes));
        std::memcpy(mesh.xyz.data(), ptr, output->bytes / 2);
        std::memcpy(mesh.normals.data(), ptr + 3 * count, output->bytes / 2);
        v.device->unmapMemory(*output->memory);
    }
    void initialize(VulkanNet &v, SurfaceMesh &mesh)
    {
        auto frame = v.cmd;
        v.cmd = v.device->allocateCommandBuffers({*v.commands, vk::CommandBufferLevel::ePrimary, 1})[0];
        v.cmd.begin(vk::CommandBufferBeginInfo{});
        v.record(job);
        if (v.shared)
            ready(v);
        vk::MemoryBarrier barrier(vk::AccessFlagBits::eShaderWrite, vk::AccessFlagBits::eHostRead);
        v.cmd.pipelineBarrier(vk::PipelineStageFlagBits::eComputeShader, vk::PipelineStageFlagBits::eHost, {}, barrier,
                              {}, {});
        v.cmd.end();
        vk::SubmitInfo submit;
        submit.setCommandBuffers(v.cmd);
        v.queue.submit(submit);
        v.queue.waitIdle();
        v.cmd = frame;
        if (!v.shared)
            read(v, mesh);
    }
};
