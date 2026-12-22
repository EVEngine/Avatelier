#include "avatelier/body/gravity_tissue.hpp"
#include "field_math.hpp"
#include <set>
#include <stdexcept>

namespace avatelier
{
namespace
{
using namespace field;
using Tet = std::array<int, 4>;
P mm(Vec3 v)
{
    return {1000. * v[0], 1000. * v[1], 1000. * v[2]};
}
Vec3 vec(P p)
{
    return {float(p.x), float(p.y), float(p.z)};
}
P rotateBy(const RigidMotion &f, P v)
{
    return f.x * v.x + f.y * v.y + f.z * v.z;
}
P local(const RigidMotion &f, P v)
{
    return {dot(f.x, v), dot(f.y, v), dot(f.z, v)};
}
struct Cell
{
    Tet ids;
    double rest, lambda;
};
struct Link
{
    int i, j;
    double rest, lambda;
};
struct Binding
{
    size_t id;
    int corner;
    double u, v, weight;
};
struct Block
{
    bool chest;
    std::string frame, name;
    std::vector<P> rest, x, velocity;
    std::vector<Cell> cells;
    std::vector<Link> edges;
    std::vector<Binding> binding;
    static constexpr int side = 5, plane = side * side;
    static double freeNode(int i)
    {
        return i >= plane ? 1. : 0.;
    }
    double det(Tet t) const
    {
        auto [a, b, c, d] = t;
        return dot(x[b] - x[a], cross(x[c] - x[a], x[d] - x[a]));
    }
    Block(const Character &bind, bool front, int sign)
        : chest(front), frame(front ? "chest" : "pelvis"),
          name((front ? "chest" : "glute") + std::string(sign > 0 ? ".L" : ".R"))
    {
        auto y = [&](const char *s) { return bind.skeleton.at(s).world_mm.y; };
        double scale = y("crown") / 1750., waist = y("lumbar");
        double cy = waist + (front ? .96 : 1.17) * (y(frame.c_str()) - waist);
        double cx = (front ? 70 : 83) * scale, rx = (front ? 79 : 112) * scale,
               ry = (front ? .51 : .84) * std::abs(y(frame.c_str()) - waist);
        double thickness = 0, depth = 0, weight = 0;
        for (size_t i = 0; i < bind.positions.size(); ++i)
        {
            auto p = mm(bind.positions[i]);
            double u = (sign * p.x - cx) / rx, v = (p.y - cy) / ry, r = u * u + v * v;
            if (r >= 1 || sign * p.x <= 0 || (front ? p.z : -p.z) < 35 * scale)
                continue;
            double trunk = 0;
            for (int j = 0; j < 4; ++j)
            {
                auto &joint = bind.skeleton.joints.at(bind.skin.at(i).joints[j]).name;
                if (joint == "pelvis" || joint == "lumbar" || joint == "chest" || joint == "upper_chest" ||
                    (!front && joint.starts_with("hip.")))
                    trunk += bind.skin[i].weights[j];
            }
            double w = trunk * std::min(1., std::abs(p.x) / (25 * scale)) * (1 - r) * (1 - r);
            if (w <= 0)
                continue;
            thickness += w * bind.fat_mm.at(i);
            depth += w * p.z;
            weight += w;
            double a = (1 + u) * 2, b = (1 + v) * 2;
            int j = std::min(3, int(a)), k = std::min(3, int(b));
            binding.push_back({i, 3 * plane + j + side * k, a - j, b - k, w});
        }
        if (!(weight > 0))
            throw std::invalid_argument("gravity tissue needs a weighted trunk");
        double h = (front ? 29 : 40) * scale + thickness / weight;
        // A tapered solid in the local frame. The innermost plane is bonded to the torso.
        for (int k = 0; k < 4; ++k)
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i)
                {
                    double u = (i - 2) * .5, v = (j - 2) * .5, t = k / 3.;
                    rest.push_back({sign * (cx + rx * u), cy + ry * v,
                                    depth / weight + (front ? 1 : -1) * h * (t * (1 - .32 * (u * u + v * v)) - 1)});
                }
        x = rest;
        velocity.resize(x.size());
        std::set<std::pair<int, int>> seen;
        // Consistent face diagonals on adjacent cells.
        for (int k = 0; k < 3; ++k)
            for (int j = 0; j < 4; ++j)
                for (int i = 0; i < 4; ++i)
                {
                    // Alternate the body diagonal to avoid a preferred shear direction.
                    int a = (k + k % 2) * plane + side * (j + j % 2) + i + i % 2;
                    std::array<int, 3> stride{1, side, plane};
                    do
                    {
                        auto offset = [&](int s) { return (s == plane ? k : s == side ? j : i) % 2 ? -s : s; };
                        int b = a + offset(stride[0]), c = b + offset(stride[1]);
                        Tet t{a, b, c, c + offset(stride[2])};
                        if (det(t) < 0)
                            std::swap(t[1], t[2]);
                        cells.push_back({t, det(t), 0});
                        for (auto u : t)
                            for (auto v : t)
                                if (u < v && freeNode(v) && seen.emplace(u, v).second)
                                    edges.push_back({u, v, len(x[v] - x[u]), 0});
                    } while (std::next_permutation(stride.begin(), stride.end()));
                }
    }
    void advance(P g, double dt)
    {
        auto old = x;
        for (size_t i = plane; i < x.size(); ++i)
            x[i] = x[i] + velocity[i] * (dt * std::exp(-(chest ? 11 : 16) * dt)) + g * (dt * dt);
        for (auto &e : edges)
            e.lambda = 0;
        for (auto &c : cells)
            c.lambda = 0;
        double alpha = (chest ? .00034 : .00016) / (dt * dt);
        for (int pass = 0; pass < 12; ++pass)
        {
            for (size_t j = 0; j < edges.size(); ++j)
            {
                auto &e = edges[pass % 2 ? edges.size() - 1 - j : j];
                auto d = x[e.i] - x[e.j];
                double l = len(d);
                double dl = (e.rest - l - alpha * e.lambda) / (freeNode(e.i) + freeNode(e.j) + alpha);
                e.lambda += dl;
                auto q = unit(d) * dl;
                x[e.i] = x[e.i] + q * freeNode(e.i);
                x[e.j] = x[e.j] - q * freeNode(e.j);
            }
            for (size_t j = 0; j < cells.size(); ++j)
            {
                auto &cell = cells[pass % 2 ? cells.size() - 1 - j : j];
                auto [a, b, c, d] = cell.ids;
                auto u = x[b] - x[a], v = x[c] - x[a], w = x[d] - x[a];
                P grad[4] = {{}, cross(v, w), cross(w, u), cross(u, v)};
                grad[0] = (grad[1] + grad[2] + grad[3]) * (-1);
                double compliance = 1e-8 * cell.rest * cell.rest / (dt * dt), denom = compliance;
                for (int l = 0; l < 4; ++l)
                    denom += freeNode(cell.ids[l]) * dot(grad[l], grad[l]);
                double dl = (cell.rest - dot(u, grad[1]) - compliance * cell.lambda) / denom;
                cell.lambda += dl;
                for (int l = 0; l < 4; ++l)
                {
                    int i = cell.ids[l];
                    x[i] = x[i] + grad[l] * (dl * freeNode(i));
                }
            }
        }
        for (auto &c : cells)
            if (!(det(c.ids) > .25 * c.rest))
                throw std::runtime_error("collapsed gravity block");
        for (size_t i = plane; i < x.size(); ++i)
            velocity[i] = (x[i] - old[i]) * (1 / dt);
    }
    GravityBlockStats apply(std::span<Vec3> positions, const RigidMotion &f) const
    {
        GravityBlockStats s{name, binding.size(), cells.size()};
        double volume = 0, ref = 0;
        for (auto &c : cells)
        {
            double v = det(c.ids);
            volume += v;
            ref += c.rest;
            s.min_ratio = std::min(s.min_ratio, v / c.rest);
            s.max_ratio = std::max(s.max_ratio, v / c.rest);
        }
        s.volume_error = std::abs(volume / ref - 1);
        auto delta = [&](int i) { return x[i] - rest[i]; };
        double sum = 0;
        for (auto [i, a, u, v, w] : binding)
        {
            auto row = [&](int j) { return delta(j) * (1 - u) + delta(j + 1) * u; };
            auto shift = rotateBy(f, row(a) * (1 - v) + row(a + side) * v) * w;
            if (dot(shift, shift) > 1e-20)
                positions[i] = vec((mm(positions[i]) + shift) * .001);
            s.surface_mm = s.surface_mm + shift * w;
            sum += w;
        }
        s.surface_mm = s.surface_mm * (1 / sum);
        return s;
    }
};
} // namespace
struct GravityTissue::Data
{
    Character bind;
    std::array<Block, 4> blocks;
    std::array<GravityBlockStats, 4> stats;
    explicit Data(const Character &b)
        : bind(b), blocks{Block(b, true, 1), Block(b, true, -1), Block(b, false, 1), Block(b, false, -1)}
    {
    }
};
GravityTissue::GravityTissue(const Character &bind) : data(std::make_unique<Data>(bind))
{
}
GravityTissue::~GravityTissue() = default;
void GravityTissue::reset()
{
    data = std::make_unique<Data>(data->bind);
}
const std::array<GravityBlockStats, 4> &GravityTissue::stats() const
{
    return data->stats;
}
void GravityTissue::offsets(std::span<Vec3> output, const RigidMotion &chest, const RigidMotion &pelvis, double dt,P gravity)
{
    if(output.size()!=data->bind.positions.size() || !(dt>0 && dt<=1 && len(gravity)<=30000))
        throw std::invalid_argument("gravity offsets");
    std::fill(output.begin(),output.end(),Vec3{});
    int steps=int(std::ceil(dt*120));
    auto blocks=data->blocks;
    auto stats=data->stats;
    for(size_t j=0;j<blocks.size();++j){
        auto &b=blocks[j];
        auto &f=b.chest?chest:pelvis;
        for(int i=0;i<steps;++i)b.advance(local(f,gravity),dt/steps);
        stats[j]=b.apply(output,f);
    }
    data->blocks=std::move(blocks);
    data->stats=std::move(stats);
}
Character GravityTissue::step(const MotionRig &rig, const MotionResult &pose, double dt, P gravity)
{
    if (!(dt > 0 && dt <= 1 && len(gravity) <= 30000))
        throw std::invalid_argument("gravity tissue step");
    auto body = rig.skin(data->bind, pose);
    auto blocks = data->blocks;
    auto stats = data->stats;
    auto raw = body.positions;
    int steps = int(std::ceil(dt * 120));
    for (size_t j = 0; j < blocks.size(); ++j)
    {
        auto &b = blocks[j];
        auto &f = pose.frames.at(b.frame);
        for (int i = 0; i < steps; ++i)
            b.advance(local(f, gravity), dt / steps);
        stats[j] = b.apply(body.positions, f);
    }
    std::vector<P> normals(raw.size());
    std::vector<bool> changed(raw.size());
    for (auto t : body.triangles)
    {
        auto face = [&](auto &v) {
            auto p = mm(v[t[0]]);
            return cross(mm(v[t[1]]) - p, mm(v[t[2]]) - p);
        };
        auto a = face(raw), b = face(body.positions);
        if (dot(a, b) < .1 * dot(a, a))
            throw std::runtime_error("gravity skin inversion");
        for (auto i : t)
        {
            normals[i] = normals[i] + b;
            if (raw[t[0]] != body.positions[t[0]] || raw[t[1]] != body.positions[t[1]] ||
                raw[t[2]] != body.positions[t[2]])
                changed[i] = true;
        }
    }
    for (size_t i = 0; i < raw.size(); ++i)
        if (changed[i] && len(normals[i]) > 1e-10)
            body.normals[i] = vec(unit(normals[i]));
    data->blocks = std::move(blocks);
    data->stats = std::move(stats);
    return body;
}
BodyMuscles GravityTissue::muscles(const MotionRig &rig, const MotionResult &pose, const Channels &activation,
                                   double seconds, TissueHistory *history, PointMm gravity)
{
    auto parts = rig.geometry(pose, false);
    std::map<std::string, MuscleDrive> drives;
    for (auto &[key, value] : activation)
        drives[key].activation = value;
    // A rejected activation or mismatched history must not consume the frame.
    auto prior = data->blocks;
    auto statsBefore = data->stats;
    try
    {
        auto posed = step(rig, pose, seconds, gravity);
        return solve_body_muscles(posed, parts, drives, true, history);
    }
    catch (...)
    {
        data->blocks = std::move(prior);
        data->stats = std::move(statsBefore);
        throw;
    }
}
} // namespace avatelier
