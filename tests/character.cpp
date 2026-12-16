#include "avatelier/character.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <numbers>
#include <set>
#include <sstream>
#include <stdexcept>

using namespace avatelier;
using P = std::array<double, 3>;
void require(bool ok, const std::string &why)
{
    if (!ok)
        throw std::runtime_error(why);
}
P sub(P a, P b)
{
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
P cross(P a, P b)
{
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double dot(P a, P b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
using Face = std::array<unsigned, 3>;
bool pierces(const Face &a, const Face &b, const std::vector<P> &p)
{
    auto v = p[b[0]], u = sub(p[b[1]], v), w = sub(p[b[2]], v), n = cross(u, w);
    for (int k = 0; k < 3; k++)
    {
        P start = sub(p[a[k]], v), d = sub(p[a[(k + 1) % 3]], p[a[k]]);
        double denom = dot(n, d);
        if (std::abs(denom) < 1e-16)
            continue;
        double t = -dot(n, start) / denom;
        if (t <= 1e-7 || t >= 1 - 1e-7)
            continue;
        for (int j = 0; j < 3; j++)
            start[j] += t * d[j];
        double x = dot(cross(start, w), n), y = dot(cross(u, start), n);
        if (x > 0 && y > 0 && x + y < dot(n, n))
            return true;
    }
    return false;
}
// Sweep Y intervals before checking non-adjacent triangle crossings.
void validate_pose(const Character &m, double angle)
{
    std::vector<P> p;
    int moved = 0;
    for (std::size_t i = 0; i < m.positions.size(); i++)
    {
        auto src = m.positions[i];
        P q{};
        for (int k = 0; k < 4; k++)
        {
            auto id = m.skin[i].joints[k];
            auto &joints = m.skeleton.joints;
            int hinge = id;
            while (hinge >= 0 && joints[hinge].name != "elbow.L" && joints[hinge].name != "knee.R")
                hinge = joints[hinge].parent;
            P cur{src[0], src[1], src[2]};
            if (hinge >= 0)
            {
                auto pivot = joints[hinge].world_mm;
                double a = angle * (joints[hinge].name == "elbow.L" ? -1 : 1) * std::numbers::pi / 180;
                double dy = src[1] - pivot.y * .001, dz = src[2] - pivot.z * .001;
                cur[1] = pivot.y * .001 + std::cos(a) * dy - std::sin(a) * dz;
                cur[2] = pivot.z * .001 + std::sin(a) * dy + std::cos(a) * dz;
            }
            for (int j = 0; j < 3; j++)
                q[j] += cur[j] * m.skin[i].weights[k];
        }
        if (std::abs(q[2] - src[2]) > .001)
            ++moved;
        p.push_back(q);
    }
    require(angle == 0 ? moved == 0 : moved > 500, "pose response");
    struct Box
    {
        P lo, hi;
        Face f;
    };
    std::vector<Box> boxes;
    for (auto f : m.triangles)
    {
        auto n = cross(sub(p[f[1]], p[f[0]]), sub(p[f[2]], p[f[0]]));
        require(dot(n, n) > 1e-20, "degenerate triangle");
        Box b{p[f[0]], p[f[0]], f};
        for (auto i : f)
            for (int j = 0; j < 3; j++)
            {
                b.lo[j] = std::min(b.lo[j], p[i][j]);
                b.hi[j] = std::max(b.hi[j], p[i][j]);
            }
        boxes.push_back(b);
    }
    std::sort(boxes.begin(), boxes.end(), [](auto &a, auto &b) { return a.lo[1] < b.lo[1]; });
    for (std::size_t i = 0; i < boxes.size(); ++i)
    {
        auto &a = boxes[i];
        for (auto j = i + 1; j < boxes.size() && boxes[j].lo[1] <= a.hi[1]; ++j)
        {
            auto &b = boxes[j];
            if (a.hi[0] < b.lo[0] || b.hi[0] < a.lo[0] || a.hi[2] < b.lo[2] || b.hi[2] < a.lo[2])
                continue;
            bool shared = false;
            for (auto x : a.f)
                for (auto y : b.f)
                    shared |= x == y;
            if (!shared && (pierces(a.f, b.f, p) || pierces(b.f, a.f, p)))
                throw std::runtime_error("surface crossing at " + std::to_string(angle));
        }
    }
}
int main()
{
    auto m = build_character({});
    auto count = m.positions.size();
    require(count == m.skin.size() && count == m.normals.size() && count == m.fat_mm.size(), "attribute count");
    std::set<std::pair<unsigned, unsigned>> edges;
    std::vector<std::vector<unsigned>> adj(count);
    for (auto t : m.triangles)
        for (int j = 0; j < 3; j++)
        {
            unsigned a = t[j], b = t[(j + 1) % 3];
            require(a < count && b < count && edges.emplace(a, b).second, "invalid or duplicate edge");
            adj[a].push_back(b);
        }
    for (auto [a, b] : edges)
        require(edges.contains({b, a}), "open seam");
    std::set<unsigned> seen{0};
    std::vector<unsigned> todo{0};
    while (!todo.empty())
    {
        auto id = todo.back();
        todo.pop_back();
        for (auto n : adj[id])
            if (seen.insert(n).second)
                todo.push_back(n);
    }
    require(seen.size() == count && count + m.triangles.size() == edges.size() / 2 + 2, "surface topology");
    std::set<unsigned> active;
    for (auto entry : m.skin)
    {
        double sum = 0;
        for (int k = 0; k < 4; k++)
        {
            require(entry.joints[k] < m.skeleton.joints.size() && entry.weights[k] >= 0, "skin range");
            if (entry.weights[k] > 0)
                active.insert(entry.joints[k]);
            sum += entry.weights[k];
        }
        require(std::abs(sum - 1) < 1e-6, "weight sum");
    }
    require(active.size() >= 24, "inactive skin joints");
    for (double angle : {0., 45., 75., 90.})
        validate_pose(m, angle);
    BodyRecipe recipe;
    recipe.fat["abdomen"] = 20;
    auto soft = build_character(recipe);
    require(m.triangles == soft.triangles && m.positions != soft.positions, "fat response");
    for (std::size_t i = 0; i < count; i++)
        if (m.positions[i][1] < .5)
            require(m.positions[i] == soft.positions[i], "fat escaped region");
    validate_pose(soft, 0);
    recipe.fat.clear();
    recipe.fat = {{"base", 0}};
    auto lean = build_character(recipe);
    for (auto x : lean.fat_mm)
        require(x == 0, "unexpected baseline");
    recipe.fat["outer_thigh.L"] = 25;
    auto thigh = build_character(recipe);
    double peak = 0;
    for (size_t i = 0; i < count; i++)
    {
        auto p = lean.positions[i];
        if (p[0] < 0 || p[1] < .55 || p[1] > 1.0)
            require(thigh.fat_mm[i] == 0, "thigh isolation");
        peak = std::max(peak, double(thigh.fat_mm[i]));
    }
    require(peak > 10, "inactive lateral thigh");
    recipe.fat = {{"base", 0}, {"lower_abdomen", 25}};
    auto lower = build_character(recipe);
    recipe.fat = {{"base", 0}, {"upper_abdomen", 25}};
    auto upper = build_character(recipe);
    auto centerY = [](const Character &c) {
        double sum = 0, weight = 0;
        for (size_t i = 0; i < c.positions.size(); ++i)
        {
            sum += c.positions[i][1] * c.fat_mm[i];
            weight += c.fat_mm[i];
        }
        return sum / weight;
    };
    require(centerY(upper) > centerY(lower) + .06, "abdomen separation");
    recipe.fat.clear();
    auto girths = measure_girths(m);
    require(std::abs(girths[0] - 960) < .1 && std::abs(girths[1] - 800) < .1 && std::abs(girths[2] - 980) < .1,
            "surface girths");
    recipe.definition = 0;
    auto smooth = build_character(recipe);
    recipe.definition = 1.5;
    auto defined = build_character(recipe);
    require(defined.triangles == smooth.triangles && defined.positions != smooth.positions, "definition control");
    auto sizes = measure_girths(defined);
    for (int j = 0; j < 3; j++)
        require(std::abs(sizes[j] - girths[j]) < .2, "definition changed girths");
    for (double angle : {0., 90.})
        validate_pose(defined, angle);
    for (double value : {-.01, 1.51})
    {
        recipe.definition = value;
        try
        {
            build_character(recipe);
            return 1;
        }
        catch (const std::invalid_argument &)
        {
        }
    }
    recipe.definition = 1;
    int groups = 0;
    for (auto &part : anatomy_geometry({}))
        if (part.tissue == Tissue::muscle)
        {
            ++groups;
            recipe.muscles = {{part.name, 1.45}};
            auto changed = build_character(recipe);
            require(m.triangles == changed.triangles && changed.positions != m.positions, "inactive " + part.name);
        }
    require(groups == 42, "paired muscles");
    std::ostringstream glb;
    write_glb(m, glb);
    auto bytes = glb.str();
    require(bytes.starts_with("glTF") && bytes.find("inverseBindMatrices") != std::string::npos, "GLB");
    recipe.muscles = {{"bad", 1}};
    try
    {
        build_character(recipe);
        return 1;
    }
    catch (const std::invalid_argument &)
    {
    }
    std::cout << count << " vertices, " << m.triangles.size() << " triangles\n";
}
