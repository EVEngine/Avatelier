#include "solver.hpp"
#include "launch.hpp"
#include "../nedo_network.hpp"
#include "../nedo_resident.hpp"
#include "avatelier/body/shoulder.hpp"
#include <cstdlib>
#include <filesystem>

namespace avatelier
{
namespace
{
GraphEdges connectivity(const Garment &g)
{
    GraphEdges edges(g.positions_mm.size());
    for (auto &f : g.faces)
        for (int a : f.vertices)
            for (int b : f.vertices)
                if (a != b)
                    edges[a].insert(b);
    return edges;
}
#include "gait.hpp"
#include "outfit.hpp"
#include "shirt.hpp"

Character makeModel(bool walking)
{
    BodyRecipe r;
    r.scapula_joints = walking;
    return build_character(r);
}
Garment loadDress(const char *path, const Character &bind, bool shirt, Pieces &pieces)
{
    std::ifstream f(path);
    if (!f)
        throw std::runtime_error("Cannot open garment pattern");
    std::ostringstream src;
    src << f.rdbuf();
    auto pattern = shirt ? arrangeShirt(src.str(), bind, pieces) : compile_pattern(src.str());
    const auto &style = avatelier::liveLaunch.garment;
    if (shirt && style == "outfit")
    {
        std::ifstream in(std::filesystem::path(path).parent_path() / "oxford.ava");
        if (!in)
            throw std::runtime_error("missing underlayer pattern");
        std::ostringstream text;
        text << in.rdbuf();
        Pieces innerPieces;
        auto inner = arrangeShirt(text.str(), bind, innerPieces);
        addUnderShirt(pattern, pieces, inner, innerPieces);
    }
    if (shirt && std::getenv("AVATELIER_REFERENCE_BEND"))
        pattern.fabric.bend = fabric_preset("cotton").bend;
    return pattern;
}
#include "elastic_skin.hpp"
#include "quad_surface.hpp"
void figureMesh(SurfaceMesh &out, const Character &body)
{
    out.xyz.resize(3 * body.positions.size());
    out.normals.resize(out.xyz.size());
    for (size_t i = 0; i < out.xyz.size(); i++)
    {
        out.xyz[i] = body.positions[i / 3][i % 3];
        out.normals[i] = body.normals[i / 3][i % 3];
    }
}
} // namespace
static bool iterativeMode()
{
    return avatelier::liveLaunch.solver=="nedo";
}
static int budget(const char *key,int fallback)
{
    int n=0;
    if(std::string_view(key)=="AVATELIER_STEPS") n=avatelier::liveLaunch.steps;
    else if(std::string_view(key)=="AVATELIER_SWEEPS") n=avatelier::liveLaunch.sweeps;
    else if(std::string_view(key)=="AVATELIER_YARN_PASSES") n=avatelier::liveLaunch.yarn;
    if(!n)return fallback;
    if(n<1||n>30)throw std::invalid_argument("bad solver budget");
    return n;
}
static int predictionStride()
{
    const char *control = std::getenv("AVATELIER_AB_NO_PREDICT");
    if(iterativeMode()){
        std::cout<<"iterative NeDO (history 1, DAT) "<<budget("AVATELIER_STEPS",3)<<"x"<<budget("AVATELIER_SWEEPS",2)<<std::endl;
        return 0;
    }
    const int stride = avatelier::liveLaunch.solver=="xpbd" ||
                       (control && std::string_view(control)=="1") ? 0 : 2;
    std::cout << "neural_stride " << stride << std::endl;
    return stride;
}
struct LiveCloth::Impl
{
    Network net;
    bool shirt;
    // Leave space at the axilla for two sleeves and both torso panels.
    const double dropAngle = shirt && avatelier::liveLaunch.garment=="outfit" ? 1.16 : 1.30;
    Character neutral;
    ArmRig arms;
    bool walk;
    Character bind, prev, body, lowered;
    Pieces pieces;
    Garment initial, g;
    std::vector<Garment::Point> from, to;
    VulkanNet device;
    QuadSurface surface;
    ElasticSkin skin;
    ResidentCloth solver;
    Vec resetState;
    Impl(const char *weights, const char *pattern, SurfaceMesh &dress, const RenderDevice *render)
        : net(weights), shirt(render && render->shirt), neutral(makeModel(render && render->walk)), arms(neutral),
          walk(render && render->walk), bind(shirt ? arms.make(neutral, 0.) : neutral), prev(bind), body(bind),
          lowered(walk ? arms.make(neutral, dropAngle) : neutral), initial(loadDress(pattern, bind, shirt, pieces)),
          g(initial), from(g.positions_mm), to(from),
          device(net, connectivity(g), "R9700", render ? render->gpu : nullptr, render ? render->device : nullptr,
                 render ? render->queue : nullptr, render ? render->family : 0),
          surface(dress, g),
          solver(
              device, g, bind, budget("AVATELIER_STEPS", iterativeMode() ? 3 : render ? (render->highQuality ? 12 : (g.inner_support.empty() ? 10 : 5)) : 14),
              budget("AVATELIER_SWEEPS", iterativeMode() ? 2 : render && !render->highQuality ? (g.inner_support.empty() ? 6 : 5) : 7),
              predictionStride(),
              [&](auto *vertices) { surface.record(device, vertices); },
              render ? std::function<void(VulkanNet::Buffer *, VulkanNet::Buffer *)>(
                           [&](auto *pose, auto *grid) { skin.record(device, bind, pose, grid, shirt); })
                     : nullptr,
              render && render->audit, iterativeMode(), iterativeMode()?budget("AVATELIER_YARN_PASSES",4):1),
          resetState(solver.state)
    {
    }
};
LiveCloth::LiveCloth(const char *weights, const char *pattern, const RenderDevice *render)
    : impl(std::make_unique<Impl>(weights, pattern, dress, render))
{
    for (auto &t : impl->bind.triangles)
        figure.indices.insert(figure.indices.end(), t.begin(), t.end());
    impl->surface.initialize(impl->device, dress);
    figureMesh(figure, impl->bind);
}
VkBuffer LiveCloth::vertexBuffer() const
{
    return impl->device.shared ? VkBuffer(*impl->surface.output->handle) : VK_NULL_HANDLE;
}
VkBuffer LiveCloth::bodyBuffer() const
{
    return impl->skin.output ? VkBuffer(*impl->skin.output->handle) : VK_NULL_HANDLE;
}
LiveCloth::~LiveCloth()
{
    if (impl->device.shared)
        impl->device.queue.waitIdle();
}
void LiveCloth::finish()
{
    impl->solver.waitPrevious();
}
void LiveCloth::step(int action, int frame, bool reset)
{
    auto &m = *impl;
    m.solver.waitPrevious();
    lastSkinMm = m.solver.peakSkinMm;
    if (m.device.shared)
        for (size_t i = 0; i < m.body.positions.size(); i++)
        {
            m.solver.pose[i * 16 + 3] = reset ? 1.f : 0.f;
            m.solver.pose[i * 16 + 7] = elastic ? 1.f : 0.f;
        }
    if (reset)
    {
        m.device.transfer(m.solver.vertices, m.resetState.data(), true);
        m.prev = m.bind;
        m.from = m.to = m.initial.positions_mm;
    }
    constexpr Action moves[] = {Action::Walk, Action::Squat, Action::FastSpin};
    if (action < 0 || action >= (m.walk ? 4 : 3))
        throw std::runtime_error("bad motion");
    travel = 0;
    if (m.shirt)
    {
        int total = 120 * action + frame;
        m.solver.sampleFrame = total;
        m.solver.pose[16 * m.body.positions.size() + 7] = float(total);
        if (!m.walk || total <= 270)
        {
            if (reset || total == 1)
                m.body = m.bind;
            guidePanels(m.initial, m.pieces, total, m.to);
        }
        else if (total <= 360)
        {
            double u = (total - 270) / 90.;
            double f = u * u * (3. - 2. * u);
            m.arms.pose(m.neutral, m.body, m.dropAngle * f);
            Gait::walk(m.neutral, m.body, m.dropAngle * f, f, 0.);
        }
        else
        {
            m.body.positions = m.lowered.positions;
            m.body.normals = m.lowered.normals;
            travel = float(Gait::walk(m.neutral, m.body, m.dropAngle, 1., (total - 360) / 30.));
        }
    }
    else
        detail::pose_cloth(m.bind, m.body, m.initial, moves[action], frame / (m.device.shared ? 30. : 24.), m.to);
    long long self = 0, human = 0;
    m.solver.frame(m.g, m.prev, m.body, m.from, m.to, self, human);
    if (!m.device.shared)
        m.surface.read(m.device, dress);
    if (!m.device.shared)
        figureMesh(figure, m.body);
    std::swap(m.prev, m.body);
    std::swap(m.from, m.to);
}
} // namespace avatelier
