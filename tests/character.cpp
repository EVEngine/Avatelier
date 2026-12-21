#include "avatelier/body/character.hpp"
#include "avatelier/body/shoulder.hpp"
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
enum class PoseCheck { full, head, abduction, knee, hip, hands };
void validate_pose(const Character &m, double angle, PoseCheck check = PoseCheck::full)
{
    const bool abduction = check == PoseCheck::abduction;
    const bool flexion = check == PoseCheck::hip;
    const bool grip = check == PoseCheck::hands && angle > 0;
    std::vector<std::array<double, 4>> rotations;
    if (grip)
        for (const auto &joint : m.skeleton.joints)
            rotations.push_back(Grip{angle, angle}.rotation(joint.name, m.hand));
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
            while (hinge >= 0 && (flexion ? joints[hinge].name != "hip.L"
                                          : abduction ? joints[hinge].name != "shoulder.L"
                                           : joints[hinge].name != "elbow.L" && joints[hinge].name != "knee.R"))
                hinge = joints[hinge].parent;
            P cur{src[0], src[1], src[2]};
            if (grip)
            {
                for (int j = id; j >= 25; j = joints[j].parent)
                {
                    auto pivot = joints[j].world_mm;
                    auto [x, y, z, w] = rotations[j];
                    P axis{x, y, z};
                    auto t = cross(axis, sub(cur, {pivot.x * .001, pivot.y * .001, pivot.z * .001}));
                    auto r = cross(axis, t);
                    for (int c = 0; c < 3; ++c)
                        cur[c] += 2 * (w * t[c] + r[c]);
                }
            }
            else if (hinge >= 0 && abduction)
            {
                auto pivot = joints[hinge].world_mm;
                double a = angle * std::numbers::pi / 180;
                double dx = src[0] - pivot.x * .001, dy = src[1] - pivot.y * .001;
                cur[0] = pivot.x * .001 + std::cos(a) * dx - std::sin(a) * dy;
                cur[1] = pivot.y * .001 + std::sin(a) * dx + std::cos(a) * dy;
            }
            else if (hinge >= 0)
            {
                auto pivot = joints[hinge].world_mm;
                double a = angle * (flexion || joints[hinge].name == "elbow.L" ? -1 : 1) * std::numbers::pi / 180;
                double dy = src[1] - pivot.y * .001, dz = src[2] - pivot.z * .001;
                cur[1] = pivot.y * .001 + std::cos(a) * dy - std::sin(a) * dz;
                cur[2] = pivot.z * .001 + std::sin(a) * dy + std::cos(a) * dz;
            }
            for (int j = 0; j < 3; j++)
                q[j] += cur[j] * m.skin[i].weights[k];
        }
        int axis = abduction || grip ? 0 : 2;
        if (std::abs(q[axis] - src[axis]) > .001)
            ++moved;
        p.push_back(q);
    }
    require(angle == 0 ? moved == 0 : moved > 500, "pose response");
    if (abduction && p.size() > 100000 && (angle == 73 || angle == 90))
    {
        const auto pivot = m.skeleton.at("shoulder.L").world_mm;
        if (angle == 73)
        {
            // Compare the superior silhouette 50 mm lateral to the pivot.
            double cap = 0;
            for (auto q : p)
                if (std::abs(1000 * q[0] - pivot.x - 50) < 3 && std::abs(q[2]) < .020)
                    cap = std::max(cap, 1000 * q[1] - pivot.y);
            require(cap > 37, "flattened deltoid");
        }
        const double stretchLimit = angle == 73 ? 3.9 : 4.4;
        // The short edges on the anterior fold used to take most
        // of the stretch between the chest and the raised humerus.
        int edges = 0;
        for (auto f : m.triangles)
        {
            if (!std::all_of(f.begin(), f.end(), [&](unsigned i) {
                    auto v = m.positions[i];
                    double x = v[0] * 1000 - pivot.x, y = v[1] * 1000 - pivot.y;
                    return x > -74 && x < 30 && y > -139 && y < -35 && v[2] > .025;
                }))
                continue;
            for (int k = 0; k < 3; ++k)
            {
                auto i = f[k], j = f[(k + 1) % 3];
                auto a = m.positions[i], b = m.positions[j];
                auto d = sub(p[i], p[j]);
                double length = std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
                require(dot(d, d) < stretchLimit * stretchLimit * length * length, "overstretched anterior axillary fold");
                ++edges;
            }
        }
        require(edges > 500, "missing anterior fold samples");
        // Folded strips can lose almost all their area before intersecting.
        int samples = 0;
        for (auto f : m.triangles)
        {
            auto rest = [&](unsigned i) -> P {
                auto v = m.positions[i];
                return {v[0], v[1], v[2]};
            };
            if (!std::all_of(f.begin(), f.end(), [&](unsigned i) {
                    auto v = rest(i);
                    double x = v[0] * 1000 - pivot.x, y = v[1] * 1000 - pivot.y;
                    return x > 0 && x < 95 && y > -45 && y < 55 && std::abs(v[2]) < .045;
                }))
                continue;
            auto a = cross(sub(rest(f[1]), rest(f[0])), sub(rest(f[2]), rest(f[0])));
            auto b = cross(sub(p[f[1]], p[f[0]]), sub(p[f[2]], p[f[0]]));
            require(dot(b,b) > .18 * .18 * dot(a,a), "collapsed deltoid strip");
            ++samples;
        }
        require(samples > 100, "missing deltoid samples");
    }
    // For the dense 1750 mm presets, every long finger should approach
    // its own palm. A loose curl can pass the crossing test alone.
    if (grip && angle == 1 && m.positions.size() > 100000)
    {
        const auto &joints = m.skeleton.joints;
        for (std::string side : {".L", ".R"})
        {
            std::vector<P> palm;
            for (size_t i = 0; i < p.size(); ++i)
                if (joints[m.skin[i].joints[0]].name == "hand" + side)
                    palm.push_back(p[i]);
            for (std::string finger : {"little", "ring", "middle", "index"})
            {
                const auto distal = finger + "3" + side;
                bool close = false;
                for (size_t i = 0; i < p.size() && !close; ++i)
                    if (m.skin[i].weights[0] > .75 && joints[m.skin[i].joints[0]].name == distal)
                        close = std::any_of(palm.begin(), palm.end(), [&](P q) {
                            auto d = sub(q, p[i]);
                            return dot(d, d) < .0025 * .0025;
                        });
                require(close, distal + " too far from palm");
            }
        }
    }
    struct Box
    {
        P lo, hi;
        Face f;
    };
    std::vector<Box> boxes;
    // Include the throat when the jaw drops below the resting chin.
    // The neck joint follows stature and the selected head count.
    const double neckY = m.skeleton.at("neck").world_mm.y * .001;
    for (auto f : m.triangles)
    {
        if (check == PoseCheck::hands && std::none_of(f.begin(), f.end(), [&](auto i) {
                return std::abs(p[i][0]) > .25 && p[i][1] < .91;
            }))
            continue;
        if (flexion && std::none_of(f.begin(), f.end(), [&](auto i) {
                return p[i][1] > .66 && p[i][1] < 1.15 && std::abs(p[i][2]) < .26 && std::abs(p[i][0]) < .23;
            }))
            continue;
        if (check == PoseCheck::knee && std::none_of(f.begin(), f.end(), [&](auto i) {
                return p[i][0] < 0 && p[i][1] > .30 && p[i][1] < .65 && std::abs(p[i][2]) < .17;
            }))
            continue;
        if (check == PoseCheck::head && p[f[0]][1] < neckY && p[f[1]][1] < neckY && p[f[2]][1] < neckY)
            continue;
        // Limit dense abduction checks to the raised shoulder and thoracic socket.
        if (abduction && p.size() > 100000 &&
            std::none_of(f.begin(), f.end(), [&](auto i) {
                return p[i][0] > .08 && p[i][0] < .34 && p[i][1] > 1.16 && p[i][1] < 1.52;
            }))
            continue;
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
                throw std::runtime_error("surface crossing at " + std::to_string(angle) +
                                         (grip ? " grip near " : " degrees near ") +
                                         std::to_string(a.lo[0]) + "," + std::to_string(a.lo[1]) + "," +
                                         std::to_string(a.lo[2]));
        }
    }
}
int main()
try
{
    auto checkQuads = [](const auto &mesh, size_t components = 1) {
        std::set<std::pair<unsigned, unsigned>> directed;
        for (auto q : mesh.quads)
        {
            require(std::set<unsigned>(q.begin(), q.end()).size() == 4, "collapsed quad");
            for (int j = 0; j < 4; ++j)
                require(q[j] < mesh.positions.size() && directed.emplace(q[j], q[(j+1)%4]).second,
                        "invalid quad edge");
        }
        for (auto [a,b] : directed)
            require(directed.contains({b,a}), "open quad boundary");
        require(mesh.positions.size() == mesh.quads.size() + 2 * components, "quad Euler characteristic");
    };
    for (auto shape : {HandControls{.9, .9, .945}, HandControls{1.1, 1.1, 1.1}})
    {
        auto preset = male_recipe();
        preset.proportions.height_mm = 1750;
        preset.proportions.heads = 7.5;
        preset.detailed = preset.finger_joints = true;
        preset.hand = shape;
        auto model = build_character(preset);
        require(model.hand.length == shape.length && model.hand.thickness == shape.thickness, "lost grip proportions");
        validate_pose(model, 1., PoseCheck::hands);
    }
    auto cage = control_cage({});
    checkQuads(cage);
    BodyRecipe dense;
    dense.detailed = true;
    auto detailed = build_character(dense);
    checkQuads(detailed);
    validate_pose(detailed, 0, PoseCheck::head);
    for (double open : {.5, 1.})
    {
        auto pose = dense;
        pose.face.jaw_open = open;
        pose.face.tongue_lift = open == 1 ? 1 : 0;
        pose.face.eye_colors = true;
        auto jaw = build_character(pose);
        require(jaw.quads == detailed.quads, "jaw changed topology");
        double drop = 0;
        int upperTeeth = 0, lowerTeeth = 0, tongue = 0;
        int chinSamples = 0, throatSamples = 0;
        for (size_t i = 0; i < jaw.positions.size(); ++i)
        {
            auto p = detailed.positions[i];
            const auto &q = jaw.positions[i];
            if (std::abs(p[0]) < .005 && p[1] > 1.530 && p[1] < 1.550 && p[2] > .100)
            {
                auto radius = [](const Vec3 &v) { return std::hypot(v[1] - 1.614, v[2] - .013); };
                require(std::abs(radius(p) - radius(q)) < .0001 && p[1] - q[1] > .017 * open,
                        "chin lost its profile during jaw rotation");
                ++chinSamples;
            }
            if (std::abs(p[0]) < .006 && p[1] > 1.490 && p[1] < 1.510 && p[2] > .035 && p[2] < .052)
            {
                require(p[2] - q[2] < .005 * open, "jaw dragged the throat backwards");
                ++throatSamples;
            }
            const auto &color = jaw.colors[i];
            // Enamel travels with one arch. The side wall between the
            // arches stretches during opening and must not show a tooth.
            const double travel = (p[1] - jaw.positions[i][1]) / open;
            if (std::abs(p[0]) < .018 && p[1] > 1.54 && p[1] < 1.59 && p[2] > .07 && p[2] < .10 &&
                travel > .005 && travel < .013 && color[0] < .94)
                require(color[2] <= .35, "enamel stretched between arches");
            if (p[1] < 1.59 && p[2] > .07 && std::abs(p[0]) < .010)
            {
                if (color[0] > .75 && color[0] - color[2] > .09)
                {
                    double dy = p[1] - jaw.positions[i][1];
                    upperTeeth += std::abs(dy) < .0002;
                    lowerTeeth += dy > .012*open;
                }
                tongue += color[0] > .47 && color[1] < .2;
            }
            if (p[1] > 1.61 || p[1] < 1.45)
                require(jaw.positions[i] == p, "jaw motion escaped lower face");
            drop = std::max(drop, double(p[1] - jaw.positions[i][1]));
        }
        require(drop > .015 * open, "jaw motion missing");
        require(chinSamples > 20 && throatSamples > 20, "missing jaw profile samples");
        require(upperTeeth > 20 && lowerTeeth > 20 && tongue > 20, "oral surface or jaw weights missing");
        validate_pose(jaw, 0, PoseCheck::head);
        if (open == 1)
        {
            auto smile = dense;
            smile.face.smile = 1;
            auto lifted = build_character(smile);
            require(lifted.quads == detailed.quads, "smile topology");
            int corners[2]{};
            for (size_t i = 0; i < lifted.positions.size(); ++i)
            {
                auto p = detailed.positions[i];
                const auto &q = lifted.positions[i];
                if (p[1] > 1.69 || p[1] < 1.5 || p[2] < .03)
                    require(p == q, "smile escaped face");
                if (q[1] > p[1] + .003 && std::abs(q[0]) > std::abs(p[0]) + .002)
                    ++corners[p[0] > 0];
                // Reproduce additive GLB weights with both targets at one.
                for (int axis = 0; axis < 3; ++axis)
                    jaw.positions[i][axis] += q[axis] - p[axis];
            }
            require(corners[0] > 20 && corners[1] > 20, "inactive smile");
            validate_pose(lifted, 0, PoseCheck::head);
            validate_pose(jaw, 0, PoseCheck::head);
        }
    }
    require(detailed.quads.size() == 64*cage.quads.size(), "three quad subdivision levels");
    require(detailed.triangles.size() == 2*detailed.quads.size(), "quad export");
    dense.face.left_open = 0;
    dense.face.eye_colors = true;
    {
        auto blink = build_character(dense);
        require(blink.quads == detailed.quads && blink.colors.size() == blink.positions.size(), "eyelid topology");
        int moved = 0, iris = 0;
        // The nasal lining also has low albedo. Identify pupil samples
        // within the orbital band of the default adult head.
        auto pupilSample = [](const Character &mesh, size_t i) {
            const auto p = mesh.positions[i];
            // The blue limbal ring can be dark in red alone.
            const auto &rgb = mesh.colors[i];
            return p[1] > 1.60 && p[1] < 1.65 && p[2] > .025 &&
                   std::max({rgb[0], rgb[1], rgb[2]}) < .05f;
        };
        for (size_t i=0; i<blink.positions.size(); ++i)
        {
            auto p = blink.positions[i];
            if (p != detailed.positions[i])
            {
                require(p[0] > 0 && p[1] > 1.59 && p[2] > .025, "blink escaped left orbit");
                ++moved;
            }
            if (pupilSample(blink, i))
            {
                require(p[0] < 0, "pupil visible on closed side");
                ++iris;
            }
        }
        require(moved > 100 && iris > 5, "inactive eye controls");
        std::ostringstream stream;
        write_glb(blink, stream);
        require(stream.str().find("COLOR_0") != std::string::npos, "missing GLB eye colors");
        require(stream.str().find("Cornea") == std::string::npos, "integrated eyes split into primitives");
        auto glance = dense;
        glance.face.gaze_yaw = 30;
        glance.face.gaze_pitch = 18;
        auto looking = build_character(glance);
        require(looking.quads == blink.quads, "gaze changed topology");
        int visible = 0;
        for (size_t i = 0; i < looking.positions.size(); ++i)
        {
            const auto &p = looking.positions[i];
            if (p[0] > 0)
                require(p == blink.positions[i] && looking.colors[i] == blink.colors[i], "gaze escaped closed lid");
            if (pupilSample(looking, i))
            {
                require(p[0] > -.029 && p[0] < -.019 && p[1] > 1.629, "incorrect pupil direction");
                ++visible;
            }
        }
        require(visible > 2, "occluded pupil at gaze limit");
        validate_pose(looking, 0, PoseCheck::head);
        glance.face.gaze_yaw = 31;
        try
        {
            build_character(glance);
            return 1;
        }
        catch (const std::invalid_argument &)
        {
        }
    }
    auto male = male_recipe(), female = female_recipe();
    auto checkChin = [](const Character &model) {
        const double crown = model.skeleton.at("crown").world_mm.y;
        const double length = (crown - model.skeleton.at("head").world_mm.y) * .134 / .118;
        double lowest = 0;
        for (auto p : model.positions)
        {
            const double down = crown - p[1] * 1000.;
            if (std::abs(p[0]) * 1000 < .04 * length && p[2] * 1000 > .30 * length && down < 1.06 * length)
                lowest = std::max(lowest, down);
        }
        require(std::abs(lowest - length) < .01, "chin misses rest height by over 0.01 mm");
    };
    // Exercise each preset at its own stature and head count. Fixed adult
    // dimensions can hide crossings in small, strongly stylized faces.
    for (auto preset : {male, female})
        for (auto age : {Age::toddler, Age::child, Age::teen, Age::adult, Age::senior})
            for (auto style : {Style::natural, Style::anime, Style::heroic, Style::chibi})
            {
                preset.proportions.age = age;
                preset.proportions.style = style;
                auto model = build_character(preset);
                checkChin(model);
                if (style == Style::chibi)
                {
                    const double crown = model.skeleton.at("crown").world_mm.y;
                    const double height = (crown - model.skeleton.at("head").world_mm.y) * .134 / .118;
                    double width = 0;
                    for (const auto& point : model.positions)
                        if (1000. * point[1] > crown - .8 * height)
                            width = std::max(width, 2000. * std::abs(point[0]));
                    require(width / height > .79 && width / height < .9, "chibi head aspect");
                }
                validate_pose(model, 0, PoseCheck::full);
                const auto g = measure_girths(model);
                if (age == Age::toddler)
                    require(std::abs(g[1] / g[0] - .94) < .02 && std::abs(g[2] / g[0] - .99) < .02,
                            "toddler torso proportions");
                if (age == Age::senior)
                    require(g[1] / g[0] > preset.dimensions.waist_mm / preset.dimensions.chest_mm + .02,
                            "senior torso proportions");
            }
    {
        std::vector<std::array<std::uint32_t, 4>> topology;
        for (auto preset : {male, female})
        {
            preset.proportions.height_mm = 1750;
            preset.proportions.heads = 7.5;
            preset.face.eye_colors = preset.face.eye_joints = true;
            preset.finger_joints = !topology.empty();
            preset.face.left_open = preset.finger_joints ? 0 : 1;
            preset.face.gaze_yaw = 26;
            preset.face.gaze_pitch = preset.finger_joints ? 18 : 0;
            auto eyes = build_character(preset);
            // Measure the front of the face, excluding ears and nape, at
            // equal stature and head count for the two adult presets.
            auto breadth = [&](double down) {
                double width = 0;
                for (const auto &p : eyes.positions)
                    if (p[2] > .035 && std::abs(1750 - 1000. * p[1] - down) < 2)
                        width = std::max(width, 2000. * std::abs(p[0]));
                return width;
            };
            const double jawRatio = breadth(200) / breadth(140);
            const bool broadJaw = preset.face.shape.jaw > 0;
            require(broadJaw ? jawRatio > .82 && jawRatio < .89 : jawRatio > .73 && jawRatio < .79,
                    "jaw to cheek breadth");
            require(breadth(190) > breadth(200) && breadth(200) > breadth(210), "jaw taper");
            require(!eyes.focused_eyes, "parallel gaze changed");
            {
                auto cropped = preset;
                cropped.face.eye_colors = false;
                cropped.face.buzz_cut = true;
                auto cut = build_character(cropped);
                require(cut.positions == eyes.positions && cut.quads == eyes.quads &&
                        cut.colors.size() == eyes.colors.size(), "buzz cut changed bind geometry");
                int scalp = 0;
                for (size_t i = 0; i < cut.colors.size(); ++i)
                {
                    const auto p = cut.positions[i];
                    if (p[1] > 1.72 && cut.colors[i][0] < .2f)
                        ++scalp;
                    if (p[1] < 1.53 || (p[2] > .077 && p[1] < 1.66))
                        require(cut.colors[i] == eyes.colors[i], "scalp pigment escaped onto face or body");
                }
                require(scalp > 100, "missing buzz cut");
            }
            auto near = preset;
            near.face.focus_mm = 420;
            near.face.gaze_pitch = -12;
            auto focused = build_character(near);
            require(focused.focused_eyes.has_value(), "missing binocular pose");
            const auto l = focused.skeleton.at("eye.L").world_mm;
            const auto r = focused.skeleton.at("eye.R").world_mm;
            const double yaw = 26 * std::numbers::pi / 180, pitch = -12 * std::numbers::pi / 180;
            for (int i : {0, 1})
            {
                const auto [x, y, z, w] = (*focused.focused_eyes)[i];
                const auto origin = i ? r : l;
                const double t = ((l.z + r.z) / 2 + 420 * std::cos(yaw) * std::cos(pitch) - origin.z) /
                                 (1 - 2 * (x*x + y*y));
                require(t > 0 && std::abs(origin.x + 2*t*(x*z + w*y) - (l.x + r.x)/2 -
                                          420 * std::sin(yaw) * std::cos(pitch)) < 1e-6 &&
                                 std::abs(origin.y + 2*t*(y*z - w*x) - (l.y + r.y)/2 -
                                          420 * std::sin(pitch)) < 1e-6, "eyes miss shared target");
            }
            if (topology.empty())
            {
                checkQuads(eyes, 3);
                topology = eyes.quads;
            }
            require(eyes.quads == topology, "eye rig topology");
            // Each nostril must retain a dark recess and a lit outer rim.
            for (int side : {-1, 1})
            {
                int recessed = 0, exposed = 0;
                for (size_t i = 0; i < eyes.positions.size(); ++i)
                {
                    const auto p = eyes.positions[i];
                    if (side * p[0] > .004 && side * p[0] < .014 && p[1] > 1.578 && p[1] < 1.590 && p[2] > .100)
                    {
                        recessed += eyes.colors[i][0] < .15f;
                        exposed += eyes.colors[i][0] > .8f;
                    }
                }
                require(recessed > 100 && exposed > 100, "missing nasal cavity contrast");
            }
            std::ostringstream rigged;
            write_glb(eyes, rigged);
            const auto bytes = rigged.str();
            require(bytes.find(R"("name":"Cornea")") != std::string::npos &&
                    bytes.find(R"("material":1)") != std::string::npos, "missing glossy globe primitive");
            validate_pose(eyes, 0, PoseCheck::head);
            // At the common 1750 mm / 7.5 head scale, check the cheek
            // transition below the lid without including the lash line.
            auto checkCheek = [](const Character &mesh, int side) {
                int samples = 0, sharp = 0;
                for (auto tri : mesh.triangles)
                {
                    if (!std::all_of(tri.begin(), tri.end(), [&](auto i) {
                            auto p = mesh.positions[i];
                            return side * p[0] > .018 && side * p[0] < .058 && p[1] > 1.605 && p[1] < 1.622 &&
                                   p[2] > .080 && mesh.normals[i][2] > .25;
                        }))
                        continue;
                    ++samples;
                    for (int k = 0; k < 3; ++k)
                    {
                        auto a = mesh.normals[tri[k]], b = mesh.normals[tri[(k + 1) % 3]];
                        if (a[0]*b[0] + a[1]*b[1] + a[2]*b[2] < std::cos(7.5 * std::numbers::pi / 180))
                        {
                            ++sharp;
                            break;
                        }
                    }
                }
                require(samples > 200 && sharp * 100 < samples, "abrupt lower lid to cheek transition");
            };
            auto neutral = preset;
            neutral.face.left_open = neutral.face.right_open = 1;
            neutral.face.gaze_pitch = 0;
            auto checkBothCheeks = [&](const Character &mesh) {
                for (int side : {-1, 1})
                    checkCheek(mesh, side);
            };
            if (preset.finger_joints)
                checkBothCheeks(build_character(neutral));
            else
                checkBothCheeks(eyes);
            if (preset.finger_joints)
                for (int side : {-1, 1})
                {
                    auto raised = preset;
                    (side > 0 ? raised.face.left_brow : raised.face.right_brow) = 1;
                    auto brow = build_character(raised);
                    require(brow.colors == eyes.colors, "brow pigment must follow the same vertices");
                    int lifted = 0;
                    int tinted = 0;
                    for (size_t i = 0; i < eyes.positions.size(); ++i)
                    {
                        auto p = eyes.positions[i];
                        if (p == brow.positions[i])
                            continue;
                        require(side * p[0] > 0 && p[1] > 1.62 && p[2] > .035, "brow escaped its side");
                        lifted += brow.positions[i][1] > p[1] + .003;
                        if (eyes.colors[i][0] < .5f && p[1] > 1.635 && brow.positions[i][1] > p[1] + .003)
                            ++tinted;
                    }
                    require(lifted > 10, "inactive brow");
                    require(tinted > 20, "brow lift missed the pigmented arch");
                }
            if (!preset.finger_joints)
            {
                auto shut = preset;
                shut.face.left_open = shut.face.right_open = 0;
                auto closed = build_character(shut);
                require(closed.quads == topology, "blink topology");
                require(closed.colors == eyes.colors, "blink morph cannot animate vertex colors");
                validate_pose(closed, 0, PoseCheck::head);
                auto expression = preset;
                expression.face.smile = 1;
                expression.face.left_brow = expression.face.right_brow = 1;
                require(std::abs(expression.face.lid_open(true) - .8) < 1e-9, "smile lid opening");
                auto wink = expression;
                wink.face.left_open = 0;
                wink.face.right_open = .5;
                require(wink.face.lid_open(true) == 0 && std::abs(wink.face.lid_open(false) - .4) < 1e-9,
                        "smile reopened a blink or ignored partial closure");
                validate_pose(build_character(wink), 0, PoseCheck::head);
                // Reproduce the exported smile delta without duplicating
                // the blink already supplied by the independent sliders.
                expression.face.smile_squint = 0;
                auto smiling = build_character(expression);
                auto closedSmile = closed;
                int cheekLift = 0;
                for (size_t i = 0; i < eyes.positions.size(); ++i)
                {
                    if (eyes.skin[i].joints[0] >= 25)
                    {
                        require(eyes.positions[i] == closed.positions[i], "blink moved the globe");
                        require(eyes.positions[i] == smiling.positions[i], "smile moved the globe");
                    }
                    const auto p = eyes.positions[i];
                    if (p[1] > 1.59 && p[1] < 1.62 && std::abs(p[0]) > .025 && smiling.positions[i][1] > p[1] + .002)
                        ++cheekLift;
                    for (int axis = 0; axis < 3; ++axis)
                        closed.positions[i][axis] = .5f * (closed.positions[i][axis] + eyes.positions[i][axis]);
                }
                require(cheekLift > 50, "missing cheek lift");
                for (size_t i = 0; i < eyes.positions.size(); ++i)
                    for (int axis = 0; axis < 3; ++axis)
                        closedSmile.positions[i][axis] += smiling.positions[i][axis] - eyes.positions[i][axis];
                validate_pose(closedSmile, 0, PoseCheck::head);
                validate_pose(closed, 0, PoseCheck::head);
                for (size_t i = 0; i < eyes.positions.size(); ++i)
                    for (int axis = 0; axis < 3; ++axis)
                        closed.positions[i][axis] += smiling.positions[i][axis] - eyes.positions[i][axis];
                validate_pose(closed, 0, PoseCheck::head);
            }
            const auto &joints = eyes.skeleton.joints;
            require(joints.size() == (preset.finger_joints ? 57 : 27), "eye joint count");
            for (std::string name : {"eye.L", "eye.R"})
            {
                const auto &joint = eyes.skeleton.at(name);
                require(joints.at(joint.parent).name == "head", "eye joint parent");
                size_t count = 0;
                double radius = 0;
                for (size_t i = 0; i < eyes.positions.size(); ++i)
                {
                    if (&joints[eyes.skin[i].joints[0]] != &joint)
                        continue;
                    auto p = eyes.positions[i];
                    auto c = joint.world_mm;
                    double r = std::hypot(p[0]*1000.-c.x, p[1]*1000.-c.y, p[2]*1000.-c.z);
                    if (!count++)
                        radius = r;
                    require(eyes.skin[i].weights[0] == 1 && std::abs(r-radius) < .001, "non-rigid globe");
                }
                require(count > 1000 && radius > 10, "missing eye geometry");
            }
        }
    }
    for (auto preset : {male, female})
    {
        preset.proportions.height_mm = 1750;
        preset.proportions.heads = 7.5;
        auto model = build_character(preset);
        for (double angle : {10., 20., 30., 40., 50., 60., 70., 73., 80., 90.})
            validate_pose(model, angle, PoseCheck::abduction);
        for (double angle : {45., 90.})
            validate_pose(model, angle, PoseCheck::hip);
    }
    // Hold stature and head count fixed so age and style must affect the face itself.
    {
        BodyRecipe shared;
        shared.proportions.height_mm = 1750;
        shared.proportions.heads = 7.5;
        auto neutral = control_cage(shared);
        for (bool bridge : {false, true})
        {
            auto narrow = shared, wide = shared;
            auto field = bridge ? &FaceShape::bridge_width : &FaceShape::alar_width;
            narrow.face.shape.*field = -1;
            wide.face.shape.*field = 1;
            auto a = control_cage(narrow), b = control_cage(wide);
            require(a.quads == neutral.quads && b.quads == neutral.quads, "nasal topology changed");
            double excursion = 0;
            for (size_t i = 0; i < a.positions.size(); ++i)
            {
                auto p = neutral.positions[i];
                if (p[1] < 1.57 || p[1] > 1.655 || p[2] < .01 || std::abs(p[0]) > .04 ||
                    (bridge ? p[1] < 1.59 : p[1] > 1.62))
                    require(a.positions[i] == p && b.positions[i] == p, "nose width escaped region");
                excursion = std::max(excursion, double(std::abs(b.positions[i][0]) - std::abs(a.positions[i][0])));
            }
            require(excursion > .001, "inactive nose width");
            wide.face.shape.*field = 1.1;
            try
            {
                control_cage(wide);
                return 1;
            }
            catch (const std::invalid_argument &)
            {
            }
        }
        for (auto age : {Age::toddler, Age::child, Age::teen, Age::adult, Age::senior})
            for (auto style : {Style::natural, Style::heroic, Style::anime, Style::chibi})
            {
                if (age == Age::adult && style == Style::natural)
                    continue;
                shared.proportions.age = age;
                shared.proportions.style = style;
                auto variant = control_cage(shared);
                require(variant.quads == neutral.quads, "facial topology changed");
                int changed = 0;
                for (size_t i = 0; i < neutral.positions.size(); ++i)
                    if (neutral.positions[i][1] > 1.58 && neutral.positions[i] != variant.positions[i])
                        ++changed;
                require(changed > 30, "inactive face profile");
            }
        for (bool young : {false, true})
        {
            auto variant = young ? female_recipe() : male_recipe();
            variant.proportions.age = young ? Age::child : Age::senior;
            variant.proportions.style = young ? Style::chibi : Style::heroic;
            variant.proportions.heads = 7.5;
            variant.proportions.height_mm = 1750;
            variant.detailed = true;
            variant.face.jaw_open = young ? .5 : 1.;
            auto face = build_character(variant);
            require(face.quads == detailed.quads, "styled face topology");
            validate_pose(face, 0, PoseCheck::head);
        }
        // Hold head size constant. Count dark pupil samples only on
        // the rigid globes so brow and eyelash colors cannot affect it.
        double previousPupil = 0;
        for (Style style : {Style::natural, Style::anime, Style::chibi})
        {
            auto variant = female;
            variant.proportions = shared.proportions;
            variant.proportions.age = Age::adult;
            variant.proportions.style = style;
            variant.face.eye_colors = variant.face.eye_joints = true;
            variant.face.left_open = .5;
            variant.face.smile = .5;
            auto face = build_character(variant);
            validate_pose(face, 0, PoseCheck::head);
            double pupil = 0, pupilEdge = 0, irisEdge = 0;
            const double eyeScale = (face.skeleton.at("crown").world_mm.y -
                                     face.skeleton.at("head").world_mm.y) / 202.;
            for (size_t i = 0; i < face.positions.size(); ++i)
                if (face.skin[i].joints[0] >= 25)
                {
                    auto center = face.skeleton.joints.at(face.skin[i].joints[0]).world_mm;
                    auto p = face.positions[i];
                    if (1000. * p[2] <= center.z)
                        continue;
                    double r = std::hypot(1000. * p[0] - center.x, 1000. * p[1] - center.y) / eyeScale;
                    // Rings have equal angular steps. Weight darkness by projected
                    // radial spacing (dr/dtheta = z) as globe size varies by style.
                    if (r > .001)
                        pupil += std::max(0., .15 - face.colors[i][2]) * (1000. * p[2] - center.z) / eyeScale;
                    if (face.colors[i][2] < .05)
                        pupilEdge = std::max(pupilEdge, r);
                    if (face.colors[i][2] < .45)
                        irisEdge = std::max(irisEdge, r);
                }
            const double factor = style == Style::natural ? 1 : style == Style::anime ? 1.2176 : 1.32;
            require(pupilEdge / factor > 1.45 && pupilEdge / factor < 2.5, "pupil extent");
            require(irisEdge / factor > 5.1 && irisEdge / factor < 6.3, "iris extent");
            require(pupil > previousPupil, "inactive stylized pupil size");
            previousPupil = pupil;
        }
        shared.face.shape.jaw = 1.1;
        try
        {
            control_cage(shared);
            return 1;
        }
        catch (const std::invalid_argument &)
        {
        }
    }
    for (auto recipe : {male, female})
    {
        recipe.proportions.height_mm = 1750;
        recipe.proportions.heads = 7.5;
        recipe.detailed = true;
        recipe.finger_joints = true;
        auto model = build_character(recipe);
        validate_pose(model, 0, PoseCheck::head);
        validate_pose(model, 0, PoseCheck::hands);
        // Project across the distal thumb in the plane of the palm.
        // World Z alone includes the length of the splayed phalanx.
        for (std::string side : {".L", ".R"})
        {
            const auto a = model.skeleton.at("thumb2" + side).world_mm;
            const auto b = model.skeleton.at("thumb3" + side).world_mm;
            const double dy = b.y - a.y, dz = b.z - a.z;
            double lo = 0, hi = 0;
            const auto distal = "thumb3" + side;
            for (size_t i = 0; i < model.positions.size(); ++i)
            {
                if (model.skeleton.joints[model.skin[i].joints[0]].name != distal)
                    continue;
                const auto p = model.positions[i];
                const double span = ((1000. * p[1] - b.y) * dz - (1000. * p[2] - b.z) * dy) / std::hypot(dy, dz);
                lo = std::min(lo, span);
                hi = std::max(hi, span);
            }
            require(hi - lo > 15 && hi - lo < 21, "preset distal thumb breadth");
        }
        for (double closure : {.5, 1.})
            validate_pose(model, closure, PoseCheck::hands);
        for (double angle : {0., 10., 20., 30., 40., 50., 60., 70., 73., 80., 90.})
            validate_pose(model, angle, PoseCheck::abduction);
        for (double angle : {73., 90., 120., 150.})
            validate_pose(pose_shoulders(model, angle, 40), 0, PoseCheck::abduction);
        {
            auto withBlades = recipe;
            withBlades.scapula_joints = true;
            auto rigged = build_character(withBlades);
            const auto first = model.skeleton.joints.size();
            require(rigged.positions == model.positions && rigged.quads == model.quads &&
                    rigged.skeleton.joints.size() == first + 2, "scapula bind invariance");
            for (size_t j = 0; j < first; ++j)
                require(model.skeleton.joints[j].name == rigged.skeleton.joints[j].name, "renumbered joint");
            const auto raised = pose_shoulders(rigged, 90, 0);
            const auto reference = pose_shoulders(model, 90, 0);
            int moved = 0, samples[2]{};
            for (size_t i = 0; i < rigged.skin.size(); ++i)
            {
                auto skin = rigged.skin[i];
                double sum = 0;
                for (int k = 0; k < 4; ++k)
                {
                    sum += skin.weights[k];
                    if (skin.joints[k] < first || !skin.weights[k])
                        continue;
                    const auto side = skin.joints[k] - first;
                    const auto p = rigged.positions[i];
                    require(side < 2 && p[2] < 0 && (side ? -p[0] : p[0]) > 0, "blade weight escaped back");
                    ++samples[side];
                    if (side)
                        require(raised.positions[i] == p, "contralateral blade moved");
                    else if (std::abs(raised.positions[i][0] - reference.positions[i][0]) > .003)
                        ++moved;
                }
                require(std::abs(sum - 1) < 1e-5, "blade weights");
            }
            require(samples[0] > 500 && samples[1] > 500 && moved > 50, "inactive scapula");
            validate_pose(raised, 0, PoseCheck::abduction);
        }
        for (double angle : {0., 60., 90.})
            validate_pose(model, angle, PoseCheck::knee);
        for (double angle : {0., 45., 90.})
            validate_pose(model, angle, PoseCheck::hip);
        auto girths = measure_girths(model);
        auto d = recipe.dimensions;
        int index = 0;
        for (double target : {d.chest_mm, d.waist_mm, d.hip_mm})
            require(std::abs(girths[index++] - target * 1750 / d.height_mm) < .3, "scaled preset girth");
        require(std::abs(model.skeleton.at("crown").world_mm.y - 1750) < .001, "equal height");
        checkChin(model);
        // Measure the outer deltoid, not the shoulder joint spacing.
        double breadth = 0;
        for (auto p : model.positions)
            if (p[1] > 1.30 && p[1] < 1.40)
                breadth = std::max(breadth, 2000. * std::abs(p[0]));
        const bool broad = recipe.dimensions.shoulder_mm == male.dimensions.shoulder_mm;
        // At this height the hanging arm must separate from the trunk
        // in projection. Sample triangle edges to avoid mistaking sparse
        // vertex spacing for a gap beneath the axillary fold.
        // Check the higher slice too. A hanging central spur can leave
        // the lower slice clear while splitting the upper gap in two.
        for (double section : {broad ? 1.275 : 1.262, broad ? 1.282 : 1.268})
        {
            std::vector<double> crossings;
            for (auto triangle : model.triangles)
                for (int i = 0; i < 3; ++i)
                {
                    auto a = model.positions[triangle[i]], b = model.positions[triangle[(i + 1) % 3]];
                    if ((a[1] < section) == (b[1] < section))
                        continue;
                    double x = a[0] + (b[0] - a[0]) * (section - a[1]) / (b[1] - a[1]);
                    if (x > .12 && x < .225)
                        crossings.push_back(x);
                }
            std::sort(crossings.begin(), crossings.end());
            double gap = 0;
            for (size_t i = 1; i < crossings.size(); ++i)
                gap = std::max(gap, crossings[i] - crossings[i - 1]);
            require(gap > .015 && gap < .045, "axillary fold clearance");
        }
        require(broad ? breadth > 500 && breadth < 560 : breadth > 450 && breadth < 510,
                "preset outer shoulder breadth");
        // Compare the central profile in the shared 1750 mm rest pose.
        auto profile = [&](double down) {
            double depth = 0;
            for (auto p : model.positions)
                if (std::abs(p[0]) < .003 && std::abs(1750 - p[1] * 1000 - down) < 1.)
                    depth = std::max(depth, 1000. * p[2]);
            return depth;
        };
        const double tip = profile(160), base = profile(174), upperLip = profile(180), lowerLip = profile(188);
        // Measure the forehead independently of the brow ridge and nose.
        auto frontalPlane = [&](double down) {
            double z = 0;
            for (auto p : model.positions)
                if (std::abs(1750 - p[1] * 1000 - down) < 2.)
                    z = std::max(z, 1000. * p[2]);
            return z;
        };
        const double recession = frontalPlane(95) - frontalPlane(60);
        require(broad ? recession > 8 && recession < 14 : recession > 1 && recession < 6,
                "preset forehead slope");
        require(tip > upperLip && upperLip > lowerLip && lowerLip > 0 && upperLip > base && upperLip - base < 6,
                "preset nose and lip profile");
        require(tip - upperLip > (broad ? 10 : 6) && tip - upperLip < (broad ? 14 : 10),
                "nasal tip projection above lip");
        require(upperLip - lowerLip > .5 && upperLip - lowerLip < 3, "lower lip setback");
        // A rounded tip turns outward on both sides. Allow the philtrum
        // to turn inward gently, without a sharp central furrow.
        int tipSamples = 0, bowSamples = 0;
        for (size_t i = 0; i < model.positions.size(); ++i)
        {
            auto p = model.positions[i];
            if (std::abs(p[0]) <= .00001 || std::abs(p[0]) >= .0015 || p[2] <= .112)
                continue;
            const double down = 1750 - 1000. * p[1];
            const double outward = (p[0] > 0 ? 1 : -1) * model.normals[i][0];
            if (down > 152 && down < 162)
            {
                require(outward > 0, "inverted nasal tip contour");
                ++tipSamples;
            }
            if (down > 176 && down < 183)
            {
                require(outward > -.25, "sharp philtrum seam");
                ++bowSamples;
            }
        }
        require(tipSamples > 30 && bowSamples > 30, "missing central face samples");
        for (int side : {-1, 1})
        {
            double ear = 0, temple = 0, cheek = 0, jaw = 0, neck = 0;
            for (auto p : model.positions)
            {
                const double x = side * p[0] * 1000.;
                if (p[1] > 1.61 && p[1] < 1.64 && std::abs(p[2]) < .029)
                    ear = std::max(ear, x);
                if (p[1] > 1.61 && p[1] < 1.64 && p[2] > .022 && p[2] < .040)
                    temple = std::max(temple, x);
                // Sample anterior to the ear so the helix cannot mask
                // a hollow beneath the cheekbone.
                if (p[2] > .022 && std::abs(p[1] - 1.595) < .0025)
                    cheek = std::max(cheek, x);
                if (p[2] > .022 && std::abs(p[1] - 1.570) < .0025)
                    jaw = std::max(jaw, x);
                if (std::abs(p[1] - 1.520) < .0025)
                    neck = std::max(neck, x);
            }
            require(ear - temple > 2 && ear - temple < 11, "preset ear projection");
            require(jaw > .85 * cheek && jaw < cheek && neck > .58 * jaw && neck < .81 * jaw,
                    "preset cheek, jaw and neck proportions");
        }
        for (auto p : model.positions)
            for (float x : p)
                require(std::isfinite(x), "nonfinite preset vertex");
    }
    auto m = build_character({});
    checkQuads(m);
    auto footBounds = [](const Character &body, int side) {
        std::array<double, 4> extents{1, 1, 0, 0};
        for (auto p : body.positions)
            if (p[1] < .075 && side*p[0] > 0)
            {
                require(p[1] >= -1e-6, "foot below floor");
                if (p[2] < 0)
                    extents[0] = std::min(extents[0], double(p[1]));
                if (p[2] > .09 && p[2] < .14)
                    extents[1] = std::min(extents[1], double(p[1]));
                extents[2] = std::max(extents[2], double(p[2]));
                extents[3] = std::max(extents[3], double(side*p[0]));
            }
        return extents;
    };
    auto leftFoot = footBounds(m, 1), rightFoot = footBounds(m, -1);
    require(leftFoot[0] < .001 && leftFoot[1] < .001, "missing heel or forefoot contact");
    for (int i=0; i<4; ++i)
        require(std::abs(leftFoot[i]-rightFoot[i]) < .0001, "asymmetric foot extent");
    BodyRecipe wider;
    wider.foot = {1.15, 1.15, 1.5};
    auto wide = build_character(wider);
    auto bounds = footBounds(wide, 1);
    require(wide.quads == m.quads && bounds[2] > leftFoot[2]+.015 && bounds[3] > leftFoot[3]+.003,
            "foot dimensions inactive");
    validate_pose(wide, 0);
    wider.foot = {.85, .85, 0};
    validate_pose(build_character(wider), 0);
    for (double length : {.85, 1., 1.15})
    {
        BodyRecipe shoe;
        shoe.foot.length = length;
        auto baseline = build_character(shoe);
        shoe.proportions.body_width = 1.2;
        const auto scaled = build_character(shoe);
        const auto snapshot = evaluate_body(shoe);
        for (int side : {-1, 1})
        {
            const auto name = side > 0 ? "toe.L" : "toe.R";
            const double pivot = 40 + 105 * length;
            require(std::abs(scaled.skeleton.at(name).world_mm.z - pivot) < .001 &&
                    std::abs(snapshot.skeleton.at(name).world_mm.z - pivot) < .001, "toe pivot ignores foot length");
            require(std::abs(footBounds(baseline, side)[2] - footBounds(scaled, side)[2]) < 1e-5,
                    "body breadth stretched foot length");
        }
    }
    BodyRecipe rigged;
    {
        auto recipe = rigged;
        recipe.toe_joints = true;
        auto feet = build_character(recipe);
        const auto &bones = feet.skeleton.joints;
        require(bones.size() == 53 && feet.positions == m.positions && feet.quads == m.quads,
                "toe rig changed bind geometry");
        auto checkToeWeights = [](const Character &model)
        {
            const auto &joints = model.skeleton.joints;
            std::set<int> active;
            for (const auto &skin : model.skin)
            {
                int chain = -1;
                for (int k = 0; k < 4; ++k)
                {
                    int j = skin.joints[k];
                    if (j < 25 || skin.weights[k] == 0 || !joints[j].name.starts_with("toe"))
                        continue;
                    active.insert(j);
                    while (joints[j].parent >= 25)
                        j = joints[j].parent;
                    require(chain == -1 || chain == j, "shared toe influence");
                    chain = j;
                }
            }
            require(active.size() == 28, "missing toe segment weights");
        };
        checkToeWeights(feet);
        recipe.finger_joints = recipe.face.eye_joints = true;
        recipe.foot = {.85, 1.15, .8};
        checkToeWeights(build_character(recipe));
        for (size_t root = 25; root < bones.size(); ++root)
        {
            auto &joint = bones[root];
            if (joint.parent >= 25)
                continue;
            auto posed = feet;
            const auto pivot = joint.world_mm;
            double lift = 0;
            const double a = 12 * std::numbers::pi / 180;
            for (size_t i = 0; i < feet.positions.size(); ++i)
            {
                const auto &skin = feet.skin[i];
                double influence = 0;
                for (int k = 0; k < 4; ++k)
                {
                    int j = skin.joints[k];
                    while (j >= 25 && bones[j].parent >= 25)
                        j = bones[j].parent;
                    if (j == int(root))
                        influence += skin.weights[k];
                }
                if (!influence)
                    continue;
                auto &p = posed.positions[i];
                const double y = p[1] - .001 * pivot.y, z = p[2] - .001 * pivot.z;
                const double dy = influence * (z * std::sin(a) + y * (std::cos(a) - 1));
                p[1] += float(dy);
                p[2] += float(influence * (z * (std::cos(a) - 1) - y * std::sin(a)));
                lift = std::max(lift, dy);
                require(std::abs(1000 * p[0] - pivot.x) < 17 && p[1] > -.0001, "toe influence escaped digit");
            }
            require(lift > .003, "inactive toe chain");
            validate_pose(posed, 0);
        }
    }
    rigged.finger_joints = true;
    auto hands = build_character(rigged);
    require(hands.skeleton.joints.size() == 55 && hands.quads == m.quads && hands.positions == m.positions,
            "hand rig changed the surface");
    std::set<unsigned> fingers;
    for (const auto &skin : hands.skin)
        for (unsigned k = 0; k < 4; ++k)
            if (skin.joints[k] >= 25 && skin.weights[k] > .25)
                fingers.insert(skin.joints[k]);
    require(fingers.size() == 30, "unweighted finger");
    validate_pose(hands, 1., PoseCheck::hands);
    std::ostringstream posed;
    write_glb(hands, posed, {1., 0.});
    auto bytesView = posed.view();
    int rotations = 0;
    for (size_t i = 0; (i = bytesView.find("\"rotation\":[", i)) != std::string_view::npos; ++i)
        ++rotations;
    require(rotations == 15 && Grip{1, 0}.rotation("index1.R")[3] == 1, "one-handed GLB grip");
    validate_pose(hands, 90);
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
    std::set<std::string> muscleNames;
    for (auto &part : anatomy_geometry({}))
        if (part.tissue == Tissue::muscle)
        {
            ++groups;
            require(muscleNames.insert(part.name).second, "duplicate muscle " + part.name);
            recipe.muscles = {{part.name, 1.45}};
            auto changed = build_character(recipe);
            require(m.triangles == changed.triangles && changed.positions != m.positions, "inactive " + part.name);
        }
    constexpr std::array cuff{"supraspinatus", "infraspinatus", "teres_minor", "subscapularis"};
    for (auto name : cuff)
        for (auto suffix : {".L", ".R"})
            require(muscleNames.contains(std::string(name) + suffix), "missing cuff " + std::string(name) + suffix);
    require(groups == 2 * (118 + int(cuff.size())), "118 body and four rotator cuff muscle pairs");
    for (const auto &name : muscleNames)
    {
        require(name.ends_with(".L") || name.ends_with(".R"), "missing muscle side " + name);
        auto other = name;
        other.back() = name.back() == 'L' ? 'R' : 'L';
        require(muscleNames.contains(other), "missing muscle " + other);
    }
    // Bind-pose axillary window. A +Z ray must meet the skin an odd
    // number of times for a contained muscle sample.
    auto axilla = [&](double h, double span, double chest, double waist, double hip,
                      BodyRecipe body = {}, int minSamples = 4801) {
        auto &d = body.dimensions;
        d.height_mm = h;
        d.shoulder_mm = span;
        d.chest_mm = chest;
        d.waist_mm = waist;
        d.hip_mm = hip;
        auto skin = build_character(body);
        validate_pose(skin, 0);
        auto measures = measure_girths(skin);
        require(std::abs(measures[0] - chest) < .1 && std::abs(measures[1] - waist) < .1 &&
                    std::abs(measures[2] - hip) < .1, "axillary fold changed girths");
        int outside = 0, tested = 0;
        std::vector<Face> faces;
        for (auto f : skin.triangles)
            if (std::any_of(f.begin(), f.end(), [&](auto i) {
                    return skin.positions[i][1] > .00060 * h && skin.positions[i][1] < .00084 * h;
                }))
                faces.push_back(f);
        for (const auto &part : anatomy_geometry(body))
        {
            if (!(part.name.starts_with("pectoralis_") || part.name.starts_with("latissimus_") ||
                  part.name.starts_with("serratus_") || part.name.starts_with("teres_")))
                continue;
            for (size_t i = 0; i < part.xyz.size(); i += 3)
            {
                double x = part.xyz[i], y = part.xyz[i+1], z = part.xyz[i+2];
                if (std::abs(x) <= .00025 * span || std::abs(x) >= .00066 * span ||
                    y <= .00064 * h || y >= .00080 * h)
                    continue;
                ++tested;
                int hits = 0;
                for (auto f : faces)
                {
                    // Promote before subtraction so adjacent faces agree on shared edges.
                    auto point = [&](unsigned id) {
                        auto p = skin.positions[id];
                        return P{p[0], p[1], p[2]};
                    };
                    auto a = point(f[0]), b = point(f[1]), c = point(f[2]);
                    if ((a[1] < y && b[1] < y && c[1] < y) || (a[1] > y && b[1] > y && c[1] > y))
                        continue;
                    double det = (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0]);
                    if (std::abs(det) < 1e-13)
                        continue;
                    double u = ((x-a[0])*(c[1]-a[1]) - (y-a[1])*(c[0]-a[0])) / det;
                    double v = ((y-a[1])*(b[0]-a[0]) - (x-a[0])*(b[1]-a[1])) / det;
                    if (u >= 0 && v >= 0 && u+v <= 1 && a[2]+u*(b[2]-a[2])+v*(c[2]-a[2]) > z)
                        ++hits;
                }
                outside += hits % 2 == 0;
            }
        }
        require(tested >= minSamples, "axillary samples " + std::to_string(tested));
        require(outside == 0, "axillary containment " + std::to_string(outside));
    };
    axilla(1550, 360, 810, 635, 855);
    axilla(1750, 420, 960, 800, 980);
    axilla(1880, 500, 1130, 860, 1020);
    axilla(1660, 440, 1090, 1030, 1180);
    auto denseFemale = female_recipe(), denseMale = male_recipe();
    denseFemale.detailed = denseMale.detailed = true;
    // The narrower female window includes 4684 samples at this resolution.
    axilla(1650, 380, 900, 710, 990, denseFemale, 4650);
    axilla(1780, 450, 1000, 830, 970, denseMale);
    std::ostringstream glb;
    write_glb(m, glb);
    auto bytes = glb.str();
    std::ostringstream raised;
    write_glb(m, raised, {}, {90, 0});
    auto node = [](const std::string &data, const std::string &name) {
        const auto start = data.find("\"name\":\"" + name + "\"");
        return data.substr(start, data.find('}', start) - start);
    };
    const auto posedBytes = raised.str();
    for (std::string part : {"clavicle", "shoulder"})
    {
        require(node(posedBytes, part + ".L").find("\"rotation\"") != std::string::npos, "missing arm elevation");
        require(node(posedBytes, part + ".R") == node(bytes, part + ".R"), "arm elevation crossed sides");
    }
    try
    {
        write_glb(m, raised, {}, {0, 151});
        return 1;
    }
    catch (const std::invalid_argument &)
    {
    }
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
catch (const std::exception &e)
{
    std::cerr << e.what() << '\n';
    return 1;
}
