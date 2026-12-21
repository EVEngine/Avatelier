#pragma once
#include "cloth_system.hpp"
#include "contact.hpp"
#include "cloth_gpu.hpp"
#include "nedo_iterative.hpp"
#include "nedo_bench.hpp"
#include <functional>
#include <numeric>
#include <set>

namespace
{
struct ResidentCloth
{
    VulkanNet &vknet;
    using B = VulkanNet::Buffer;
    using P = Mesh::Point;
    using V = std::array<float, 4>;
    struct Constraint
    {
        V ids{}, data{}, aux{};
    };
    struct Batch
    {
        int start, count;
    };
    std::vector<Constraint> constraints;
    std::vector<Batch> springs, folds;
    Vec state, pose;
    B *vertices, *geometry, *animation, *grid, *contacts, *scales;
    vk::UniqueFence fence;
    const int steps, iterations, rate;
    size_t neuralEnd;
    std::string prefix;
    int rows, faces, bodyFaces, bodySize;
    void color(std::vector<Constraint> &list, int arity, std::vector<Batch> &batches)
    {
        std::vector<std::vector<bool>> used;
        std::vector<std::vector<Constraint>> groups;
        for (auto e : list)
        {
            size_t k = 0;
            for (; k < groups.size(); k++)
            {
                bool conflict = false;
                for (int j = 0; j < arity; j++)
                    conflict |= used[k][int(e.ids[j])];
                if (!conflict)
                    break;
            }
            if (k == groups.size())
            {
                groups.emplace_back();
                used.emplace_back(rows, false);
            }
            groups[k].push_back(e);
            for (int j = 0; j < arity; j++)
                used[k][int(e.ids[j])] = true;
        }
        for (auto &group : groups)
        {
            batches.push_back({int(constraints.size()), int(group.size())});
            constraints.insert(constraints.end(), group.begin(), group.end());
        }
    }
    void define(std::string name, auto value)
    {
        std::ostringstream s;
        s << std::setprecision(12) << std::showpoint << value;
        prefix += "#define " + name + " (" + s.str() + ")\n";
    }
    int kernel(std::string body, int count)
    {
        auto &v = vknet;
        int id = int(v.jobs.size());
        v.dispatch(prefix + clothSource + solveSource + iterativeSource +
                       "\nvoid main(){int i=int(gl_GlobalInvocationID.x);if(i<count){" + body + "}}",
                   {vertices, geometry, animation, grid, contacts, v.input, v.directions, scales},
                   std::max(1, (count + 127) / 128));
        return id;
    }
    ResidentCloth(VulkanNet &v, const Mesh &g, const avatelier::Character &body, int substeps, int sweeps, int cadence,
                  std::function<void(B *)> renderSurface = {}, std::function<void(B *, B *)> skin = {},
                  bool diagnostics = false, bool learned = false, int yarnPasses = 1, bool groupBodyFaces = true)
        : vknet(v), steps(substeps), iterations(sweeps), rate(cadence), rows(v.rows), faces(int(g.faces.size())),
          bodyFaces(int(body.triangles.size())), bodySize(int(body.positions.size()))
    {
        using namespace avatelier;
        fence = v.device->createFenceUnique({});
        std::cout << "budget " << steps << "x" << iterations << " neural stride " << rate
                  << " iterative " << learned << " yarn passes " << yarnPasses << std::endl;
        if (steps < 2 || steps > 32 || iterations < 1 || iterations > (learned ? 30 : 24) || rate < 0 || rate > steps)
            throw std::invalid_argument("bad solver settings");
        double dt = 1. / ((v.shared ? 30 : 24) * steps);
        auto sys = [&] {
            if (g.seams.empty() || g.seams.front().partners.empty())
                return avatelier::detail::prepare_cloth(g, dt, true);
            auto freePanels = g;
            std::fill(freePanels.pinned.begin(), freePanels.pinned.end(), false);
            return avatelier::detail::prepare_cloth(freePanels, dt, true);
        }();
        state.resize(32 * rows);
        int freeCount = 0;
        for (int i = 0; i < rows; i++)
        {
            for (int k = 0; k < 3; k++)
                state[i * 32 + k] = float(g.positions_mm[i][k]);
            state[i * 32 + 3] = float(sys.inv[i]);
            state[i * 32 + 7] = g.pinned[i] ? 1.f : 0.f;
            freeCount += sys.inv[i] > 0;
        }
        if (!freeCount)
            throw std::runtime_error("no free vertices");
        std::vector<Constraint> list;
        for (size_t j = 0; j < g.springs.size(); j++)
        {
            auto &s = g.springs[j];
            if (sys.alpha[j] <= 0)
                continue;
            bool stretch = s.kind == Mesh::Kind::Stretch;
            list.push_back(
                {{float(s.a), float(s.b)},
                 {float(s.length), float(sys.alpha[j]), float(s.length * (stretch ? 1.10 : 1.15)), float(stretch)}});
        }
        color(list, 2, springs);
        int ns = int(constraints.size());
        list.clear();
        for (size_t j = 0; j < sys.hinges.size(); j++)
        {
            auto &f = sys.hinges[j];
            bool authored = j < g.folds.size();
            bool inner=!g.inner_support.empty() && f.ids[0]>=int(g.inner_support.size());
            double k = authored ? g.crease_nmm : (inner?g.inner_bend:g.fabric.bend) * .008;
            if (k <= 0)
                continue;
            auto [a, b, c, d] = f.ids;
            list.push_back({{float(a), float(b), float(c), float(d)},
                            {float(f.angle), float(1. / (1000 * k * dt * dt)), float(authored ? g.release : 0.), float(k)}});
        }
        color(list, 4, folds);
        int cf = int(constraints.size());
        define("CF", cf);
        define("CF_COUNT", faces);
        auto triangle = [&](auto f) { constraints.push_back({{float(f[0]), float(f[1]), float(f[2])}}); };
        // One incident face owns each vertex/edge for inter-garment tests.
        // Its swept bounds contain the feature even on an open panel boundary.
        std::set<std::pair<int,int>> owned;
        for (auto &f : g.faces)
        {
            triangle(f.vertices);
            if (!learned && g.inner_support.empty()) continue;
            int mask = 0;
            for (int k = 0; k < 3; ++k)
            {
                int a = f.vertices[k], b = f.vertices[(k+1)%3];
                if (owned.emplace(a,a).second) mask |= 1<<k;
                if (owned.emplace(std::min(a,b),std::max(a,b)).second) mask |= 8<<k;
            }
            constraints.back().ids[3] = float(mask);
        }
        define("BF", int(constraints.size()));
        for (auto f : body.triangles)
            triangle(f);
        int adj = int(constraints.size());
        define("ADJ", adj);
        int outerCount=int(g.inner_support.size());
        define("OUTER_COUNT",outerCount);
        constraints.resize(adj + rows+outerCount);
        for(int i=0;i<outerCount;i++){
            int v=g.inner_support[i];
            if(v!=-1 && (v<outerCount || v>=rows))throw std::invalid_argument("invalid underlayer vertex");
            constraints[adj+rows+i].ids[0]=float(v+1);
        }
        // The lining lies between the skin and the back shell. Reserve one
        // collision thickness on the shell rather than squeezing both onto skin.
        const bool lined=std::any_of(g.seams.begin(),g.seams.end(),[](const auto &s){return s.a=="lining";});
        for(auto [v,a,b,d]:g.layer_samples){
            if(lined)constraints.at(adj+a).aux[1]=-1.f;
            auto &sample=constraints.at(adj+v).aux;
            sample[1]=float(a+1);sample[2]=float(b);sample[3]=float(d);
        }
        int stitches = 0;
        bool sleeves = false;
        for (auto &seam : g.seams)
            for (size_t j = 0; j < seam.partners.size(); ++j)
            {
                int a = seam.particles.at(j), b = seam.partners[j];
                if(seam.attachment){
                    auto &u=constraints.at(adj+a).data[3], &w=constraints.at(adj+b).data[3];
                    if(a==b || u || w) throw std::runtime_error("overlapping sleeve attachments");
                    u=float(b+1); w=float(a+1);
                    float length=0;
                    for(int k=0;k<3;k++){
                        float d=float(g.positions_mm[a][k]-g.positions_mm[b][k]);
                        length+=d*d;
                    }
                    constraints[adj+a].aux[0]=constraints[adj+b].aux[0]=std::sqrt(length);
                    sleeves=true;
                    ++stitches;
                    continue;
                }
                if (a == b || constraints.at(adj + a).data[0] || constraints.at(adj + b).data[0])
                    throw std::runtime_error("dynamic stitch endpoints must be disjoint");
                float phase = g.pinned[a] ? 0.f : 1.f;
                float delay = seam.partners.size() > 1 ? float(j) / float(seam.partners.size() - 1) : 0.f;
                constraints[adj + a].data = {float(b + 1), phase, delay, constraints[adj+a].data[3]};
                constraints[adj + b].data = {float(a + 1), phase, delay, constraints[adj+b].data[3]};
                ++stitches;
            }
        audit = diagnostics && stitches;
        if(audit){
            auditHinges=sys.hinges;
            if(outerCount){
                auditMesh.inner_support=g.inner_support;
                auditMesh.faces=g.faces;
                auditMesh.springs=g.springs;
            }
            auditMesh.positions_mm.resize(rows);
            std::cout<<"bend_setting "<<g.fabric.bend<<'\n';
        }
        if (audit && 6 + 7 * rows + faces > 9 * rows)
            throw std::runtime_error("insufficient sewing diagnostic storage");
        define("SEWING", stitches ? 1 : 0);
        if (stitches)
            std::cout << "dynamic_stitches " << stitches << " particles " << rows << std::endl;
        std::vector<std::vector<Constraint>> links(rows);
        for (int j = 0; j < ns; j++)
        {
            auto ids = constraints[j].ids;
            for (int k = 0; k < 2; k++)
                links[int(ids[k])].push_back({{float(j), ids[1 - k]}});
        }
        for (int i = 0; i < rows; i++)
        {
            constraints[adj + i].ids[0] = float(constraints.size());
            constraints.insert(constraints.end(), links[i].begin(), links[i].end());
            constraints[adj + i].ids[1] = float(constraints.size());
        }
        for (auto &l : links)
            l.clear();
        for (int j = 0; j < faces; j++)
            for (int i : g.faces[j].vertices)
                links[i].push_back({{0, 0, float(cf + j)}});
        for (int i = 0; i < rows; i++)
        {
            constraints[adj + i].ids[2] = float(constraints.size());
            constraints.insert(constraints.end(), links[i].begin(), links[i].end());
            constraints[adj + i].ids[3] = float(constraints.size());
        }
        define("MU",double(g.fabric.shear));
        define("BULK",double(g.fabric.stretch));
        // Weld lifetimes form a forest. When a second seam reaches a corner
        // the old groups expire exactly when the merged group takes over.
        std::vector<Constraint> welds, members;
        define("WELDED", learned ? 1 : 0);
        int aliases=int(constraints.size());
        define("WELD_ALIAS",aliases);
        if(learned)constraints.resize(aliases+rows);
        int merged=0, largest=0;
        if(learned && stitches){
            std::vector<std::pair<float,std::pair<int,int>>> edges;
            for(int i=0;i<rows;i++){
                auto &d=constraints[adj+i].data;
                for(int k:{0,3}){
                    int j=int(d[k])-1;
                    if(j>i)edges.push_back({k==3?68.f:82.f+120.f*d[1]+32.f*d[2],{i,j}});
                }
            }
            std::sort(edges.begin(),edges.end());
            std::vector<int> root(rows),active(rows,-1);
            std::iota(root.begin(),root.end(),0);
            std::vector<std::vector<int>> sets(rows);
            for(int i=0;i<rows;i++)sets[i].push_back(i);
            for(auto [at,edge]:edges){
                int a=root[edge.first],b=root[edge.second];
                if(a==b)continue;
                if((a<outerCount)!=(b<outerCount))throw std::logic_error("cross-garment weld");
                if(a>b)std::swap(a,b);
                for(int r:{a,b})if(active[r]>=0)welds[active[r]].ids[3]=at;
                for(int i:sets[b]){root[i]=a;sets[a].push_back(i);}
                sets[b].clear();
                int first=int(members.size());
                double mass=0;
                for(int i:sets[a]){
                    if(sys.inv[i]<=0)throw std::logic_error("pinned weld endpoint");
                    mass+=1./sys.inv[i];
                }
                for(int i:sets[a])members.push_back({{float(i),float(1./(mass*sys.inv[i]))}});
                active[a]=int(welds.size());
                welds.push_back({{float(first),float(members.size()),at,1.e20f}});
                largest=std::max(largest,int(sets[a].size()));
                ++merged;
            }
            for(int i=0;i<rows;i++){
                int r=root[i];
                constraints[aliases+i].ids={float(r),active[r]<0?0.f:welds[active[r]].ids[2]};
            }
            std::cout<<"weld dofs "<<rows<<" -> "<<rows-merged<<" max_group "<<largest<<std::endl;
        }
        define("WELD",int(constraints.size()));
        constraints.insert(constraints.end(),welds.begin(),welds.end());
        define("WMEM",int(constraints.size()));
        constraints.insert(constraints.end(),members.begin(),members.end());
        define("HIST",int(constraints.size()));
        if(learned){
            if(!outerCount || !v.shared)throw std::invalid_argument("iterative NeDO requires live outfit");
            Constraint initial{};
            initial.aux.fill(float(std::log(.0001)));
            constraints.resize(constraints.size()+rows,initial);
        }
        define("INERT",int(constraints.size()));
        if(learned)constraints.resize(constraints.size()+rows);
        define("REST",int(constraints.size()));
        if(learned)for(auto &f:g.faces){
            auto [a,b,d]=f.corners;
            auto x=g.flat_mm[a],y=g.flat_mm[b],z=g.flat_mm[d];
            double u=y[0]-x[0],v0=y[1]-x[1],w=z[0]-x[0],q=z[1]-x[1],det=u*q-v0*w;
            if(std::abs(det)<1.e-8)throw std::invalid_argument("degenerate material triangle");
            constraints.push_back({{float(q/det),float(-v0/det),float(-w/det),float(u/det)},
                                   {float(.5*std::abs(det))}});
        }
        define("DRAG", g.fabric.drag);
        if (constraints.size() > 16777216)
            throw std::runtime_error("constraint index overflow");
        int bc = std::max(1, bodyFaces * 96), cc = faces * 32, hc = std::max(4096, faces * (outerCount ? 48 : 16));
        prefix = "#version 450\n" + prefix;
        const int groupSize = groupBodyFaces ? 8 : 1;
        define("BODY_GROUP_SIZE", groupSize);
        int groups = (bodyFaces + groupSize - 1) / groupSize;
        define("BODY_FACES", bodyFaces);
        define("GROUPS", std::max(1, groups));
        define("B_CAP", bc);
        define("C_CAP", cc);
        define("H_CAP", hc);
        define("N", rows);
        define("NB", bodySize);
        define("SKIN_ENABLED", skin ? 1 : 0);
        define("STEPS", steps);
        define("DT", dt);
        define("CLEARANCE", std::max(0., g.clearance_mm));
        define("FRICTION", g.fabric.friction);
        define("DAMP", std::exp(-g.fabric.damping * dt));
        define("WOVEN", int(g.woven));
        define("ANCHOR", g.band_anchor);
        define("FREE_COUNT", freeCount);
        pose.resize(16 * bodySize + 8 * rows);
        vertices = v.alloc(state.size(), state);
        static_assert(sizeof(Constraint) == 48);
        Vec data(12 * constraints.size());
        std::memcpy(data.data(), constraints.data(), data.size() * 4);
        geometry = v.alloc(12 * constraints.size(), std::move(data));
        animation = v.alloc(pose.size());
        grid = v.alloc(8 + ((bodySize + 3) / 4 + 1) * 4 + 131072 + 65536 + ((bc + 3) & ~3) + 16 * std::max(1, groups) +
                       4 * (bc + cc));
        contacts = v.alloc(12 * (hc+outerCount+1));
        // Compile once, then replay the network and physics dispatches in a single primary buffer.
        auto newCmd = [&]() {
            v.cmd = v.device->allocateCommandBuffers({*v.commands, vk::CommandBufferLevel::ePrimary, 1})[0];
            v.cmd.begin(vk::CommandBufferBeginInfo{});
        };
        newCmd();
        v.rows = 1;
        scales = v.dense(11, v.dense(10, v.pooled, "v/=1.+exp(-v);"));
        v.rows = rows;
        neuralEnd = v.jobs.size();
        int clear = kernel(
            "head[i]=-1;bucketSize[i]=0;if(i==0){hits[H_CAP+OUTER_COUNT].ids=ivec4(0);compactSize=0;unused1=0;errors=0;bodyNodes=0;pushes=0;bodyPushes=0;}",
            65536);
        int clearSelf = kernel("head[i+65536]=-1;if(i==0){clothNodes=0;pairs=0;}", 65536);
        int bodyIndex = kernel("indexBody(i);", groups);
        int reserve = kernel("reserveBucket(i);", 65536);
        int scatter = kernel("scatterBody(i);", groups);
        int anchor = kernel("anchorVertex(i);", rows);
        int air = kernel("airForce(i);", faces);
        int pred = kernel("predictVertex(i);", rows);
        int clothIndex = kernel("indexCloth(i);", faces);
        int track = outerCount ? kernel("trackPatch(i);",outerCount) : -1;
        int find = kernel("detect(i,0);", faces);
        int repair = outerCount ? kernel("detect(i,1);",faces) : -1;
        auto optionalJob=[&](const char *code,int n){return learned&&n?kernel(code,n):-1;};
        int setup=optionalJob("prepareStep(i);",rows);
        int initialize=optionalJob("initializeCandidate(i);",rows);
        int tri=optionalJob("membrane(i);",faces);
        int bends=optionalJob("hingeForce(i+start);",cf-ns);
        int contactBoxes=optionalJob("indexIteration(i,false);",faces);
        int sweepBoxes=optionalJob("indexIteration(i,true);",faces);
        int contactsGrad=optionalJob("detect(i,2);",faces);
        int dat=optionalJob("detect(i,3);",faces);
        int potentialJob=optionalJob("potential(i);",rows);
        int hist=optionalJob("historyInput(i);",128);
        int stepJob=optionalJob("proposeIteration(i);",rows);
        int threadSweep=optionalJob("detect(i,4);",faces);
        int nw=int(welds.size());
        int weldState=optionalJob("reduceWeld(i,0);",nw);
        int weldForce=optionalJob("reduceWeld(i,1);",nw);
        int weldMove=optionalJob("reduceWeld(i,2);",nw);
        int weldClip=optionalJob("reduceWeld(i,3);",nw);
        int weldEnd=optionalJob("reduceWeld(i,4);",nw);
        int threadProposal=optionalJob("threadProposal(i);",rows);
        int applyThread=optionalJob("applyThread(i);",rows);
        int stageCorrection=optionalJob("stageCorrection(i);",rows);
        int commitCorrection=optionalJob("commitCorrection(i);",rows);
        int accept=optionalJob("acceptIteration(i);",rows);
        int grad = kernel("gradient(i);", rows);
        int features = kernel("encode(i);", 128);
        int proposal = kernel("propose(i);", rows);
        int spring = kernel("solveSpring(start+i);", ns);
        int lock = kernel("lockYarn(start+i);", ns);
        int fold = kernel("solveFold(start+i);", int(sys.hinges.size()));
        int applyMid = kernel("applyMidpoint(i);", rows);
        int mid = kernel("midpoint(i);", ns);
        int layers = g.layer_samples.empty() ? -1 : kernel("separateLayers(i);", rows);
        int guard = layers<0 ? -1 : kernel("guardLayer(i);",rows);
        int inter = outerCount ? kernel("interGarment(i);",outerCount) : -1;
        int center = stitches ? kernel("panelContact(i);", faces) : -1;
        int project = kernel("projectVertex(i);", rows);
        // A single outfit can have tens of thousands of simultaneous contacts.
        // Spread strided pair lists across more workgroups on the shared queue.
        const int pairThreads = outerCount ? 16384 : 1024;
        int recheck = outerCount ? kernel("for(int j=i;j<min(pairs,H_CAP);j+=count)guardPatch(j);",pairThreads) : -1;
        int resolve = outerCount ? kernel("applyGuard(i);",outerCount) : -1;
        int pairsJob = kernel("for(int j=i;j<min(pairs,H_CAP);j+=count)projectPair(j);", pairThreads);
        // Input is dead after the last inference. Reuse it for packed frame readback.
        int pack =
            v.shared
                ? kernel("if(i==0){features[0]=float(errors);features[1]=float(unused1); }", 1)
                : kernel("for(int "
                         "k=0;k<3;k++)features[3*i+k]=p[i].x[k];if(i==0){features[3*N]=float(errors);features[3*N+1]="
                         "float(pushes);features[3*N+2]=float(bodyPushes);}",
                         rows);
        int attach = sleeves ? kernel("attachSleeve(i);", rows) : -1;
        int join = stitches ? kernel("sewEdge(i);", rows) : -1;
        int inspect = audit ? kernel("inspectShirt(i);", std::max(rows, faces)) : -1;
        int finish = kernel(learned?"finishVertex(i);limitCarry(i);":"finishVertex(i);", rows);
        v.cmd.end();
        newCmd();
        for (int t = 0; t < steps; t++)
        {
            int iteration = 0;
            auto run = [&](int id, int n, int start = 0) {
                if (!n)
                    return;
                int pc[] = {t, start, n, iteration};
                v.cmd.pushConstants(*v.pl, vk::ShaderStageFlagBits::eCompute, 0, sizeof(pc), pc);
                v.record(id, (n + 127) / 128);
            };
            auto safeStep = [&] {
                run(weldMove,nw);
                run(clearSelf,65536);
                run(sweepBoxes,faces);
                run(dat,faces);
                run(weldClip,nw);
            };
            auto truncateCorrections = [&] {
                run(stageCorrection,rows);
                safeStep();
                run(commitCorrection,rows);
            };
            if (t == 0)
            {
                run(clear, 65536);
                if (skin)
                    skin(animation, grid);
                run(bodyIndex, groups);
                run(reserve, 65536);
                run(scatter, groups);
            }
            run(clearSelf, 65536);
            run(weldState,nw);
            run(air, faces);
            run(pred, rows);
            if(!learned){
                run(clothIndex, faces);
                run(find, faces);
                if(track>=0)run(track,outerCount);
            }
            bool neural = !learned && rate > 0 && t % rate == 0;
            if (neural)
            {
                iteration = -1;
                run(pairsJob, pairThreads);
                iteration = 0;
            }
            if (neural || (!learned && g.release > 0))
                run(grad, rows);
            if (neural)
            {
                run(features, 128);
                for (size_t id = 0; id < neuralEnd; id++)
                    v.record(id);
                run(proposal, rows);
            }
            if(learned){
                run(setup,rows);
                safeStep();
                run(initialize,rows);
            }
            for (; iteration < iterations; iteration++)
            {
                auto sweep = [&](int id, const std::vector<Batch> &batches) {
                    for (size_t k = 0; k < batches.size(); k++)
                    {
                        auto b = batches[iteration % 2 ? batches.size() - 1 - k : k];
                        run(id, b.count, b.start);
                    }
                };
                if(learned){
                    // Refit for the candidate at this iteration, not the prediction
                    // at the start of the time step.
                    run(clearSelf,65536);
                    run(contactBoxes,faces);
                    run(contactsGrad,faces);
                    run(tri,faces);
                    run(bends,cf-ns,ns);
                    run(potentialJob,rows);
                    run(weldForce,nw);
                    run(hist,128);
                    for(size_t id=0;id<neuralEnd;id++)v.record(id);
                    run(stepJob,rows);
                    safeStep();
                    run(accept,rows);
                    // Keep the same hard woven yarn strain limits in both arms.
                    // No elastic XPBD spring or bending sweeps in this branch.
                    if(g.woven)for(int pass=0;pass<yarnPasses;pass++){
                        sweep(lock,springs);
                        if(pass+1<yarnPasses){
                            if(stitches)run(join,rows);
                            if(sleeves)run(attach,rows);
                        }
                    }
                }else{
                    if (g.band_anchor)run(anchor,rows);
                    sweep(spring,springs);
                    sweep(fold,folds);
                    if(g.woven && (iteration%3==2 || iteration==iterations-1))sweep(lock,springs);
                }
                if (iteration == iterations - 1 && g.band_anchor && bodySize)
                {
                    run(mid, ns);
                    run(applyMid, rows);
                }
                if(learned && iteration==iterations-1){
                    run(clearSelf,65536);
                    run(clothIndex,faces);
                    run(find,faces);
                    if(track>=0)run(track,outerCount);
                }
                if(!learned || iteration==iterations-1)run(pairsJob, pairThreads);
                if(stitches && iteration==iterations-1)run(center,faces);
                if(layers>=0)run(layers,rows);
                if(inter>=0&&(!learned||iteration==iterations-1))run(inter,outerCount);
                run(project, rows);
                if (stitches)
                    run(join, rows);
                if (sleeves) run(attach, rows);
                if(learned && iteration+1<iterations)truncateCorrections();
            }
            if (recheck>=0){
                // Recheck once more before rendering to catch corrections
                // redistributed by the final join at the sleeve cap.
                for(int pass=0;pass<(t==steps-1?2:1);++pass){
                    run(recheck,pairThreads);
                    run(resolve,outerCount);
                    if(stitches)run(join,rows);
                    if(sleeves)run(attach,rows);
                }
            }
            if (repair>=0 && t==steps-1){
                // Rebuild swept bounds after constraint motion. All reads of
                // particle positions precede the correction dispatch.
                for(int pass=0;pass<(learned?1:3);pass++){
                    run(clearSelf,65536);
                    run(clothIndex,faces);
                    run(repair,faces);
                    run(resolve,outerCount);
                    if(stitches)run(join,rows);
                    if(sleeves)run(attach,rows);
                }
            }
            if(guard>=0) run(guard,rows);
            if(learned){
                truncateCorrections();
                if(stitches||sleeves){
                    run(threadProposal,rows);
                    run(weldMove,nw);
                    run(clearSelf,65536);
                    run(sweepBoxes,faces);
                    run(threadSweep,faces);
                    run(weldClip,nw);
                    run(applyThread,rows);
                    if(guard>=0)run(guard,rows);
                }
            }
            run(finish, rows);
            run(weldEnd,nw);
            if (t == steps - 1)
            {
                run(pack, v.shared ? 1 : rows);
                if (audit)
                    run(inspect, std::max(rows, faces));
            }
        }
        if (renderSurface)
            renderSurface(vertices);
        vk::MemoryBarrier readback(vk::AccessFlagBits::eShaderWrite, vk::AccessFlagBits::eHostRead);
        v.cmd.pipelineBarrier(vk::PipelineStageFlagBits::eComputeShader, vk::PipelineStageFlagBits::eHost, {}, readback,
                              {}, {});
        v.cmd.end();
        std::cout << "resident_compute_jobs " << v.jobs.size() << std::endl;
        std::cout << "body_triangles " << bodyFaces << " spring_colors " << springs.size() << " fold_colors "
                  << folds.size() << std::endl;
    }
    // Only the capture job maps cloth positions. No extra benchmark readback.
    Mesh auditMesh;
    std::vector<Mesh::Fold> auditHinges;
    void measureBending(const float *data)
    {
        auto y=data+2+2*rows+faces;
        for(int i=0;i<rows;++i)
            auditMesh.positions_mm[i]={y[rows+i],y[i],y[2*rows+i]};
        if(sampleFrame<=360)return;
        double total=0;
        int count=0;
        for(auto &hinge:auditHinges){
            double angle=std::abs(std::remainder(avatelier::fold_angle(auditMesh,hinge)-hinge.angle,6.283185307179586));
            total+=angle;
            count+=angle>.3490658504; // 20 degrees
        }
        if(!auditHinges.empty())std::cout<<"bend "<<sampleFrame<<' '<<total*57.295779513/auditHinges.size()
                                        <<' '<<count<<' '<<auditHinges.size()<<'\n';
    }
    void inspectOutfit(){
        const auto &x=auditMesh.positions_mm;
        const int outer=int(auditMesh.inner_support.size());
        std::vector<P> normals(rows);
        auto delta=[&](int a,int b){return P{x[a][0]-x[b][0],x[a][1]-x[b][1],x[a][2]-x[b][2]};};
        for(auto &f:auditMesh.faces){
            auto [a,b,d]=f.vertices;
            if(a<outer)continue;
            auto u=delta(b,a),v=delta(d,a);
            for(int i:f.vertices)for(int k=0;k<3;k++)
                normals[i][k]+=u[(k+1)%3]*v[(k+2)%3]-u[(k+2)%3]*v[(k+1)%3];
        }
        double peakStrain=0,sumStrain=0;
        size_t edgeCount=0;
        for (auto &s:auditMesh.springs){
            if(s.kind!=Mesh::Kind::Stretch || s.length<=0)continue;
            auto d=delta(s.a,s.b);
            double strain=std::hypot(d[0],d[1],d[2])/s.length-1.;
            sumStrain+=strain*strain;
            peakStrain=std::max(peakStrain,std::abs(strain));
            edgeCount++;
        }
        std::cout<<"strain "<<sampleFrame<<" "<<std::sqrt(sumStrain/std::max<size_t>(1,edgeCount))
                 <<" "<<peakStrain<<'\n';
        // Independent diagnostic on the simulated triangles, excluding decorative trim.
        // Sweep along X, reject disjoint Y/Z intervals, then test strict edge crossings.
        if(sampleFrame>0){
            struct Box { P lo,hi; int index; };
            std::vector<Box> boxes;
            for(int j=0;j<int(auditMesh.faces.size());++j){
                auto f=auditMesh.faces[j].vertices;
                Box b{x[f[0]],x[f[0]],j};
                for(int i:f)for(int k=0;k<3;k++){
                    b.lo[k]=std::min(b.lo[k],x[i][k]);
                    b.hi[k]=std::max(b.hi[k],x[i][k]);
                }
                boxes.push_back(b);
            }
            auto cross=[](P a,P b){return P{a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};};
            auto dot=[](P a,P b){return std::inner_product(a.begin(),a.end(),b.begin(),0.);};
            auto cuts=[&](auto f,auto g){
                P u=delta(g[1],g[0]),v=delta(g[2],g[0]);
                for(int k=0;k<3;k++){
                    P d=delta(f[(k+1)%3],f[k]),s=delta(f[k],g[0]),h=cross(d,v),q=cross(s,u);
                    double det=dot(u,h);
                    if(std::abs(det)<1e-9)continue;
                    double a=dot(s,h)/det,b=dot(d,q)/det,t=dot(v,q)/det;
                    if(a>0&&b>0&&a+b<1&&t>0&&t<1)return true;
                }
                return false;
            };
            std::sort(boxes.begin(),boxes.end(),[](auto &a,auto &b){return a.lo[0]<b.lo[0];});
            std::map<std::string,int> byPanel;
            int count=0;
            for(size_t i=0;i<boxes.size();i++){
                auto &a=boxes[i];auto &f=auditMesh.faces[a.index];
                for(size_t j=i+1;j<boxes.size()&&boxes[j].lo[0]<=a.hi[0];j++){
                    auto &b=boxes[j];
                    if(b.lo[1]>a.hi[1]||a.lo[1]>b.hi[1]||b.lo[2]>a.hi[2]||a.lo[2]>b.hi[2])continue;
                    auto &g=auditMesh.faces[b.index];
                    if((f.vertices[0]<outer)==(g.vertices[0]<outer))continue;
                    if(cuts(f.vertices,g.vertices)||cuts(g.vertices,f.vertices)){
                        count++;
                        byPanel[f.vertices[0]<outer?f.panel:g.panel]++;
                    }
                }
            }
            std::cout<<"crossings "<<sampleFrame<<" "<<count;
            for(auto &[name,num]:byPanel)std::cout<<" "<<name<<"="<<num;
            std::cout<<'\n';
        }
        int n=0,inside=0,worst=-1;double minimum=1e9;
        for(int i=0;i<outer;i++){
            int a=auditMesh.inner_support[i];if(a<0)continue;
            auto u=delta(i,a),v=normals[a];
            double gap=std::inner_product(u.begin(),u.end(),v.begin(),0.)/std::max(1e-9,std::hypot(v[0],v[1],v[2]));
            if(gap<minimum){minimum=gap;worst=i;}
            n++;inside+=gap<0;
        }
        std::cout<<"outfit "<<sampleFrame<<' '<<n<<' '<<inside<<' '<<minimum<<' '<<worst<<'\n';
    }
    bool audit = false;
    int sampleFrame = 0;
    bool pending = false;
    float peakSkinMm = 0;
    void waitPrevious()
    {
        if (!pending)
            return;
        auto &v = vknet;
        if (v.device->waitForFences(*fence, true, UINT64_MAX) != vk::Result::eSuccess)
            throw std::runtime_error("GPU wait failed");
        pending = false;
        if (audit)
        {
            const size_t bytes = (6 + 7 * rows + faces) * sizeof(float);
            auto *data = static_cast<const float *>(v.device->mapMemory(*v.input->memory, 0, bytes));
            if(sampleFrame>360 || !auditMesh.inner_support.empty())measureBending(data);
            if(!auditMesh.inner_support.empty()){
                inspectOutfit();
                std::cout<<"dat "<<sampleFrame<<" "<<data[5+7*rows+faces]<<'\n';
                std::cout<<"ccd "<<sampleFrame<<" "<<data[2+7*rows+faces]<<" "<<data[3+7*rows+faces]<<' '<<data[4+7*rows+faces]<<'\n';
            }
            double sum = 0, worst = 0; float top=-1e9;
            int pairs = 0, inside = 0;
            float layerMin=1000;int reversed=0, samples=0;
            for(int i=0;i<rows;i++){
                float d=data[2+6*rows+faces+i];
                if(d==1000) continue;
                layerMin=std::min(layerMin,d);reversed+=d<0;++samples;
            }
            if(samples)std::cout<<"layers "<<sampleFrame<<" "<<samples<<" "<<reversed<<" "<<layerMin<<'\n';
            float minimum = 1000;
            for (int i = 0; i < rows; ++i)
            {
                float d = data[2 + i];top=std::max(top,data[2+2*rows+faces+i]);
                for(float gap : {d,data[2+5*rows+faces+i]})
                if (gap >= 0)
                {
                    ++pairs;
                    sum += gap;
                    worst = std::max(worst, double(gap));
                }
            }
            for (int i = 0; i < rows + faces; ++i)
            {
                float d = data[2 + rows + i];
                minimum = std::min(minimum, d);
                inside += d < 0;
            }
            if(sampleFrame%60==0){
                auto y=data+2+2*rows+faces;
                for(int i=0;i<rows;i++) if(data[2+rows+i]<0)
                    std::cout<<"inside "<<i<<" "<<y[rows+i]<<" "<<y[i]<<" "<<y[2*rows+i]<<" "<<data[2+rows+i]<<'\n';
            }
            v.device->unmapMemory(*v.input->memory);
            std::cout << "audit " << sampleFrame << " " << sum / std::max(1, pairs) << " " << worst << " " << inside
                      << " " << minimum << ' ' << top << '\n';
        }
        float status[2];
        std::memcpy(status, v.device->mapMemory(*v.input->memory, 0, sizeof(status)), sizeof(status));
        v.device->unmapMemory(*v.input->memory);
        peakSkinMm = status[1] * .001f;
        if (status[0] != 0)
            throw std::runtime_error("GPU solver instability or overflow flags " + std::to_string(status[0]));
    }
    void frame(Mesh &g, const avatelier::Character &prev, const avatelier::Character &body, const std::vector<P> &from,
               const std::vector<P> &to, long long &self, long long &human)
    {
        for (int i = 0; i < bodySize; i++)
            for (int k = 0; k < 3; k++)
            {
                pose[i * 16 + k] = prev.positions[i][k] * 1000;
                pose[i * 16 + 4 + k] = prev.normals[i][k];
                pose[i * 16 + 8 + k] = body.positions[i][k] * 1000;
                pose[i * 16 + 12 + k] = body.normals[i][k];
            }
        for (int i = 0; i < rows; i++)
            for (int k = 0; k < 3; k++)
            {
                pose[16 * bodySize + i * 8 + k] = float(from[i][k]);
                pose[16 * bodySize + i * 8 + 4 + k] = float(to[i][k]);
            }
        auto &v = vknet;
        v.transfer(animation, pose.data(), true);
        vk::SubmitInfo info;
        info.setCommandBuffers(v.cmd);
        v.device->resetFences(*fence);
        v.queue.submit(info, *fence);
        if (v.shared)
        {
            pending = true;
            return;
        }
        if (v.device->waitForFences(*fence, true, UINT64_MAX) != vk::Result::eSuccess)
            throw std::runtime_error("GPU wait failed");
        const size_t bytes = (3 * rows + 3) * sizeof(float);
        std::memcpy(state.data(), v.device->mapMemory(*v.input->memory, 0, bytes), bytes);
        v.device->unmapMemory(*v.input->memory);
        int status[] = {int(state[3 * rows]), int(state[3 * rows + 1]), int(state[3 * rows + 2])};
        if (status[0])
            throw std::runtime_error("GPU overflow or instability flags " + std::to_string(status[0]));
        self += status[1];
        human += status[2];

        for (int i = 0; i < rows; i++)
            for (int k = 0; k < 3; k++)
            {
                float x = state[3 * i + k];
                if (!std::isfinite(x))
                    throw std::runtime_error("nonfinite position");
                g.positions_mm[i][k] = x;
            }
    }
};
} // namespace
namespace
{
int runResident(const Network &net, Mesh g, const GraphEdges &edges, int frames, const std::string &stem,
                const std::string &action, int steps, int sweeps, int cadence)
{
    using namespace avatelier;
    if (frames < 1 || frames > 240)
        throw std::invalid_argument("frames 1..240");
    const auto initial = g;
    auto start = Clock::now();
    const char *device = std::getenv("AVATELIER_VK_DEVICE");
    VulkanNet vknet(net, edges, device && *device ? device : "R9700");
    bool fitted = g.clearance_mm >= 0;
    auto bind = fitted ? build_character({}) : Character{};
    auto body = bind, prev = bind;
    auto from = g.positions_mm, to = from;
    auto motion = std::map<std::string, Action>{{"walk", Action::Walk},
                                                {"spin", Action::Spin},
                                                {"fast-spin", Action::FastSpin},
                                                {"squat", Action::Squat},
                                                {"layers", Action::Still}}
                      .at(action);
    if (!fitted && motion != Action::Still)
        throw std::runtime_error("motion requires body");
    ResidentCloth solver(vknet, g, bind, steps, sweeps, cadence);
    std::cout << "setup_ms " << elapsed(start) << " steps " << steps << " sweeps " << sweeps << " neural_stride "
              << cadence << std::endl;
    long long self = 0, human = 0;
    std::vector<double> times;
    std::vector<std::vector<Mesh::Point>> trajectory;
    for (int frame = 1; frame <= frames; frame++)
    {
        start = Clock::now();
        if (fitted)
            avatelier::detail::pose_cloth(bind, body, initial, motion, frame / 24., to);
        solver.frame(g, prev, body, from, to, self, human);
        times.push_back(elapsed(start));
        trajectory.push_back(g.positions_mm);
        std::swap(prev, body);
        std::swap(from, to);
    }
    std::ofstream samples(stem + ".csv");
    samples << "frame,ms\n";
    for (int i = 0; i < frames; i++)
        samples << i + 1 << "," << times[i] << "\n";
    samples.close();
    if (!samples)
        throw std::runtime_error("cannot save frame times");
    double avg = std::accumulate(times.begin(), times.end(), 0.) / frames;
    std::sort(times.begin(), times.end());
    std::cout << "ms_frame " << avg << " fps " << 1000 / avg << " p95 " << times[int(.95 * frames)] << " max_ms "
              << times.back() << " missed "
              << std::count_if(times.begin(), times.end(), [](double t) { return t > 1000. / 24; }) << " self " << self
              << " human " << human << std::endl;
    int worst = 0, wa = 0, wb = 0;
    double sign = 0;
    double peak = 0, minGap = 1e9;
    size_t inside = 0;
    std::ofstream out(stem + ".f32", std::ios::binary);
    std::unique_ptr<avatelier::detail::BodySurface> surface;
    if (fitted)
        surface = std::make_unique<avatelier::detail::BodySurface>(body);
    for (int frame = 1; frame <= frames; frame++)
    {
        if (fitted)
        {
            avatelier::detail::pose_cloth(bind, body, initial, motion, frame / 24., to);
            surface->refit();
        }
        auto &x = trajectory[frame - 1];
        for (auto point : x)
        {
            if (surface)
            {
                double gap = surface->project(point, 0, false);
                inside += gap < 0;
                minGap = std::min(gap, minGap);
            }
            float xyz[3] = {float(point[0]), float(point[1]), float(point[2])};
            out.write(reinterpret_cast<const char *>(xyz), sizeof(xyz));
        }
        for (auto &s : g.springs)
            if (s.kind != Mesh::Kind::Bend)
            {
                double sum = 0;
                for (int k = 0; k < 3; k++)
                {
                    double d = x[s.a][k] - x[s.b][k];
                    sum += d * d;
                }
                double strain = std::sqrt(sum) / s.length - 1;
                if (std::abs(strain) > peak)
                {
                    peak = std::abs(strain);
                    sign = strain;
                    worst = frame;
                    wa = s.a;
                    wb = s.b;
                }
            }
    }
    out.close();
    std::ofstream obj(stem + ".obj");
    g.obj(obj);
    obj.close();
    if (!out || !obj)
        throw std::runtime_error("output failed");
    std::cout << "worst " << worst << " " << wa << " " << wb << " signed " << sign << " peak_strain " << peak
              << " inside " << inside;
    if (fitted)
        std::cout << " min_gap_mm " << minGap;
    if (action == "layers")
    {
        if (!self || g.positions_mm.size() != 50)
            throw std::runtime_error("expected layer contacts");
        double gap = g.positions_mm[37][2] - g.positions_mm[12][2];
        std::cout << " layer_gap " << gap;
        if (!(gap > 3 && gap < 6))
            throw std::runtime_error("layer separation failed");
    }
    std::cout << std::endl;
    return 0;
}
} // namespace
