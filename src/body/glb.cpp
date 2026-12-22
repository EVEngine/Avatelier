#include "avatelier/body/shoulder.hpp"
#include "avatelier/body/slide.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <iomanip>
#include <locale>
#include <numbers>
#include <sstream>
#include <stdexcept>

namespace avatelier
{
namespace
{
using Matrix = std::array<float, 16>;
struct Stream
{
    std::string binary;
    std::ostringstream views, accessors;
    int count = 0, viewCount = 0;
    template <typename T>
    int view(const std::vector<T> &data, int target)
    {
        if (viewCount)
            views << ',';
        views << R"({"buffer":0,"byteOffset":)" << binary.size() << R"(,"byteLength":)" << data.size() * sizeof(T);
        if (target)
            views << R"(,"target":)" << target;
        views << '}';
        binary.append(reinterpret_cast<const char *>(data.data()), sizeof(T) * data.size());
        return viewCount++;
    }
    template <typename T>
    void push(const std::vector<T> &data, int type, const char *shape, int target, std::string bounds = {})
    {
        if (count++)
            accessors << ',';
        accessors << R"({"bufferView":)" << view(data, target) << R"(,"componentType":)" << type << R"(,"count":)" << data.size()
                  << R"(,"type":")" << shape << '"' << bounds << '}';
    }
    void sparse(const std::vector<Vec3> &data, const std::string &bounds = {})
    {
        std::vector<std::uint32_t> ids;
        std::vector<Vec3> values;
        for (size_t i = 0; i < data.size(); ++i)
            if (data[i] != Vec3{})
            {
                ids.push_back(std::uint32_t(i));
                values.push_back(data[i]);
            }
        if (count++)
            accessors << ',';
        accessors << R"({"componentType":5126,"type":"VEC3","count":)" << data.size() << bounds;
        if (!ids.empty())
            accessors << R"(,"sparse":{"count":)" << ids.size()
                      << R"(,"indices":{"componentType":5125,"bufferView":)" << view(ids, 0)
                      << R"(},"values":{"bufferView":)" << view(values, 0) << "}}";
        accessors << '}';
    }
};
void word(std::ostream &os, std::uint32_t x)
{
    os.write(reinterpret_cast<const char *>(&x), 4);
}
} // namespace
std::array<double, 4> Grip::rotation(std::string_view joint, HandControls hand) const
{
    if (!(left >= 0 && left <= 1 && right >= 0 && right <= 1))
        throw std::invalid_argument("grip outside [0,1]");
    const bool positive = joint.ends_with(".L");
    const double amount = positive ? left : right;
    if (!amount || (!positive && !joint.ends_with(".R")) || joint.size() < 4)
        return {0, 0, 0, 1};
    const int segment = joint[joint.size() - 3] - '1';
    const auto digit = joint.substr(0, joint.size() - 3);
    if (segment < 0 || segment > 2)
        return {0, 0, 0, 1};
    const double sign = positive ? -1 : 1;
    const double unit = amount * std::numbers::pi / 360;
    if (digit == "thumb")
    {
        // Oppose the thumb across the palm before bending the distal joints.
        constexpr double bend[]{26, 23, 29};
        double a = bend[segment] * unit;
        if (!segment)
            return {0, sign * .6 * std::sin(a), sign * .8 * std::sin(a), std::cos(a)};
        return {std::sin(a), 0, 0, std::cos(a)};
    }
    if (digit != "little" && digit != "ring" && digit != "middle" && digit != "index")
        return {0, 0, 0, 1};
    // Shorter digits meet the heel of the palm earlier in the curl.
    constexpr double curl[]{82, 94, 62};
    const double reach = digit == "little" ? .90 : digit == "ring" ? .935 : .96;
    // Longer phalanges swing the pad farther from the palm. Thicker
    // pads make contact earlier. Fit the arc in bind-space proportions.
    const double contact = 1 + .28 * (hand.length - 1) - .12 * (hand.thickness - 1);
    double a = unit * curl[segment] * reach * contact;
    return {0, 0, sign * std::sin(a), std::cos(a)};
}

std::array<double, 2 * ArmRaise::slide_angles.size()> ArmRaise::slide_weights() const
{
    std::array<double, 2 * slide_angles.size()> weights{};
    for (int side = 0; side < 2; ++side)
    {
        const double angle = side ? right : left;
        if (!(angle >= 0 && angle <= slide_angles.back()))
            throw std::invalid_argument("arm elevation outside [0,150]");
        const auto i = std::lower_bound(slide_angles.begin(), slide_angles.end(), angle) - slide_angles.begin();
        const double lo = i ? slide_angles[i-1] : 0;
        const double t = (angle - lo) / (slide_angles[i] - lo);
        weights[2*i + side] = t;
        if (i)
            weights[2*i - 2 + side] = 1 - t;
    }
    return weights;
}
struct Morph
{
    const Character *pose;
    std::string name;
    double weight;
    int side = 0;
};
static void emit_glb(const Character &mesh, std::ostream &os, std::vector<Morph> targets, Grip grip,
                     ArmRaise raise)
{
    static_assert(std::endian::native == std::endian::little && sizeof(float) == 4);
    if (mesh.positions.empty() || mesh.positions.size() != mesh.normals.size() ||
        mesh.positions.size() != mesh.skin.size() || mesh.triangles.empty() || mesh.skeleton.joints.empty())
        throw std::invalid_argument("inconsistent character");
    if (!mesh.colors.empty() && mesh.colors.size() != mesh.positions.size())
        throw std::invalid_argument("inconsistent vertex colors");
    auto &joints = mesh.skeleton.joints;
    if ((grip.left || grip.right) &&
        std::none_of(joints.begin(), joints.end(), [](const auto &j) { return j.name == "thumb1.L"; }))
        throw std::invalid_argument("grip requires finger joints");
    const auto left = raise.left ? shoulder_pose(mesh.skeleton, Side::left, raise.left) : ShoulderPose{};
    const auto right = raise.right ? shoulder_pose(mesh.skeleton, Side::right, raise.right) : ShoulderPose{};
    if (raise.slide && raise.slide_targets)
        throw std::invalid_argument("select either fixed or sampled shoulder slide");
    Character slide;
    if (raise.slide)
    {
        if (!raise.left && !raise.right)
            throw std::invalid_argument("shoulder slide requires arm elevation");
        slide = shoulder_slide_target(mesh, raise.left, raise.right);
        targets.push_back({&slide, "shoulderSlide", 1});
    }
    Stream bin;
    std::ostringstream json, bounds;
    for (auto *stream : {&json, &bounds, &bin.views, &bin.accessors})
    {
        stream->imbue(std::locale::classic());
        *stream << std::setprecision(10);
    }
    auto lo = mesh.positions[0], hi = lo;
    for (auto p : mesh.positions)
        for (int j = 0; j < 3; j++)
        {
            lo[j] = std::min(lo[j], p[j]);
            hi[j] = std::max(hi[j], p[j]);
        }
    bounds << R"(,"min":[)" << lo[0] << ',' << lo[1] << ',' << lo[2] << R"(],"max":[)" << hi[0] << ',' << hi[1] << ','
           << hi[2] << ']';
    bin.push(mesh.positions, 5126, "VEC3", 34962, bounds.str());
    bin.push(mesh.normals, 5126, "VEC3", 34962);
    std::vector<std::array<std::uint16_t, 4>> ids;
    std::vector<std::array<float, 4>> weights;
    for (auto &sw : mesh.skin)
    {
        ids.push_back(sw.joints);
        weights.push_back(sw.weights);
    }
    bin.push(ids, 5123, "VEC4", 34962);
    bin.push(weights, 5126, "VEC4", 34962);
    // Only rigid globe triangles use the glossy material. The eyelids and
    // socket are head-weighted and stay with the surrounding skin.
    std::vector<std::uint32_t> indices, globes;
    auto ocular = [&](std::uint32_t i) {
        const auto &name = joints.at(ids.at(i)[0]).name;
        return name == "eye.L" || name == "eye.R";
    };
    for (auto t : mesh.triangles)
    {
        auto &out = std::all_of(t.begin(), t.end(), ocular) ? globes : indices;
        out.insert(out.end(), t.begin(), t.end());
    }
    bin.push(indices, 5125, "SCALAR", 34963);
    std::vector<Matrix> inverse;
    json
        << R"({"asset":{"version":"2.0","generator":"Avatelier"},"scene":0,"scenes":[{"nodes":[0,1]}],"nodes":[{"name":"Body","mesh":0,"skin":0})";
    for (int i = 0; i < int(joints.size()); i++)
    {
        auto &j = joints[i];
        auto a = j.local_mm, b = j.world_mm;
        auto q = (j.name == "eye.L" || j.name == "eye.R") ? mesh.eye_rotation : grip.rotation(j.name, mesh.hand);
        if (mesh.focused_eyes && (j.name == "eye.L" || j.name == "eye.R"))
            q = (*mesh.focused_eyes)[j.name == "eye.R"];
        const auto &pose = j.name.ends_with(".L") ? left : right;
        if (pose.lift_rad && (j.name == "clavicle.L" || j.name == "clavicle.R"))
            q = {0, 0, std::sin(pose.collar_rad / 2), std::cos(pose.collar_rad / 2)};
        if (pose.lift_rad && (j.name == "scapula.L" || j.name == "scapula.R"))
        {
            const auto root = joints.at(j.parent).world_mm;
            const auto tip = pose.frame.acromion;
            a = {tip.x - root.x, tip.y - root.y, tip.z - root.z};
            // Default shoulder_pose has zero contact yaw. Apply blade
            // rotation about Z followed by tilt about X.
            const double u = std::cos(pose.tilt_rad / 2), v = std::sin(pose.tilt_rad / 2);
            const double c = std::cos(pose.blade_rad / 2), s = std::sin(pose.blade_rad / 2);
            q = {v * c, -v * s, u * s, u * c};
        }
        if (pose.lift_rad && (j.name == "shoulder.L" || j.name == "shoulder.R"))
        {
            // Express the moving glenoid in the rotated clavicle frame.
            // Inverse binds still refer to the original world positions.
            const auto &g = pose.frame.glenoid;
            const auto &root = pose.rest.sternum;
            const double c = std::cos(pose.collar_rad), s = std::sin(pose.collar_rad);
            a = {c * (g.x - root.x) + s * (g.y - root.y),
                 c * (g.y - root.y) - s * (g.x - root.x), g.z - root.z};
            // Rz(relative elevation) * R(upper arm axis, external twist).
            const double half = (pose.lift_rad - pose.collar_rad) / 2;
            const double u = std::cos(half), v = std::sin(half);
            const double t = std::sin(pose.twist_rad / 2), w = std::cos(pose.twist_rad / 2);
            const auto axis = pose.axis;
            q = {t * (u * axis.x - v * axis.y), t * (u * axis.y + v * axis.x),
                 u * t * axis.z + v * w, u * w - v * t * axis.z};
        }
        inverse.push_back(
            {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, float(-b.x * .001), float(-b.y * .001), float(-b.z * .001), 1});
        json << R"(,{"name":)" << std::quoted(j.name) << R"(,"translation":[)" << a.x * .001 << ',' << a.y * .001 << ','
             << a.z * .001 << ']';
        if (q[3] != 1)
            json << R"(,"rotation":[)" << q[0] << ',' << q[1] << ',' << q[2] << ',' << q[3] << ']';
        bool first = true;
        for (int k = i + 1; k < int(joints.size()); k++)
            if (joints[k].parent == i)
            {
                json << (first ? R"(,"children":[)" : ",") << k + 1;
                first = false;
            }
        if (!first)
            json << ']';
        json << '}';
    }
    bin.push(inverse, 5126, "MAT4", 0);
    if (!mesh.colors.empty())
        bin.push(mesh.colors, 5126, "VEC3", 34962);
    int target = bin.count;
    auto writeTarget = [&](const Character *pose, int side, bool sparse) {
        if (pose->quads != mesh.quads || pose->positions.size() != mesh.positions.size() ||
            pose->normals.size() != mesh.normals.size())
            throw std::invalid_argument("incompatible morph target");
        std::vector<Vec3> offsets(mesh.positions.size()), normals(mesh.positions.size());
        Vec3 minimum{}, maximum{};
        for (size_t i = 0; i < offsets.size(); ++i)
            for (int axis = 0; axis < 3; ++axis)
            {
                if (side && side * mesh.positions[i][0] <= 0)
                    continue;
                float d = pose->positions[i][axis] - mesh.positions[i][axis];
                minimum[axis] = std::min(minimum[axis], d);
                maximum[axis] = std::max(maximum[axis], d);
                offsets[i][axis] = d;
                normals[i][axis] = pose->normals[i][axis] - mesh.normals[i][axis];
            }
        bounds.str("");
        bounds << R"(,"min":[)" << minimum[0] << ',' << minimum[1] << ',' << minimum[2]
               << R"(],"max":[)" << maximum[0] << ',' << maximum[1] << ',' << maximum[2] << ']';
        if (sparse)
        {
            bin.sparse(offsets, bounds.str());
            bin.sparse(normals);
        }
        else
        {
            bin.push(offsets, 5126, "VEC3", 34962, bounds.str());
            bin.push(normals, 5126, "VEC3", 34962);
        }
    };
    for (const auto &m : targets)
        writeTarget(m.pose, m.side, false);
    if (raise.slide_targets)
    {
        const auto weights = raise.slide_weights();
        size_t k = 0;
        for (double angle : ArmRaise::slide_angles)
        {
            const auto sample = shoulder_slide_target(mesh, angle, angle);
            for (int side : {1, -1})
            {
                writeTarget(&sample, side, true);
                std::string name = side > 0 ? "shoulderSlideLeft" : "shoulderSlideRight";
                targets.push_back({nullptr, name + std::to_string(int(angle)), weights[k++], side});
            }
        }
    }
    json << R"(],"skins":[{"skeleton":1,"inverseBindMatrices":5,"joints":[)";
    for (unsigned i = 0; i < joints.size(); i++)
        json << (i ? "," : "") << i + 1;
    json << R"(]}],)";
    if (!globes.empty())
        json << R"("materials":[{"name":"Skin","pbrMetallicRoughness":{"metallicFactor":0,"roughnessFactor":0.76}},)"
             << R"({"name":"Cornea","pbrMetallicRoughness":{"metallicFactor":0,"roughnessFactor":0.16}}],)";
    json << R"("meshes":[{"primitives":[)";
    auto primitive = [&](int index, int material) {
        json << R"({"attributes":{"POSITION":0,"NORMAL":1,"JOINTS_0":2,"WEIGHTS_0":3)"
             << (mesh.colors.empty() ? "" : R"(,"COLOR_0":6)") << R"(},"indices":)" << index;
        if (!globes.empty())
            json << R"(,"material":)" << material;
        if (!targets.empty())
        {
            json << R"(,"targets":[)";
            for (size_t i = 0; i < targets.size(); ++i)
                json << (i ? "," : "") << R"({"POSITION":)" << target + 2*i << R"(,"NORMAL":)" << target + 2*i + 1 << '}';
            json << ']';
        }
        json << '}';
    };
    primitive(4, 0);
    if (!globes.empty())
    {
        json << ',';
        primitive(bin.count, 1);
        bin.push(globes, 5125, "SCALAR", 34963);
    }
    json << ']';
    if (!targets.empty())
    {
        json << R"(,"extras":{"targetNames":[)";
        for (size_t i = 0; i < targets.size(); ++i)
            json << (i ? "," : "") << std::quoted(targets[i].name);
        json << R"(]},"weights":[)";
        for (size_t i = 0; i < targets.size(); ++i)
            json << (i ? "," : "") << targets[i].weight;
        json << ']';
    }
    json << R"(}],"buffers":[{"byteLength":)"
        << bin.binary.size() << R"(}],"bufferViews":[)" << bin.views.str() << R"(],"accessors":[)"
        << bin.accessors.str() << "]}";
    auto text = json.str();
    while (text.size() % 4)
        text += ' ';
    word(os, 0x46546c67);
    word(os, 2);
    word(os, std::uint32_t(28 + text.size() + bin.binary.size()));
    word(os, std::uint32_t(text.size()));
    word(os, 0x4e4f534a);
    os << text;
    word(os, std::uint32_t(bin.binary.size()));
    word(os, 0x004e4942);
    os << bin.binary;
    if (!os)
        throw std::runtime_error("GLB write failed");
}
void write_glb(const Character &mesh, std::ostream &os, Grip grip, ArmRaise raise)
{
    emit_glb(mesh, os, {}, grip, raise);
}
void write_jaw_glb(const BodyRecipe &recipe, std::ostream &os, Grip grip, ArmRaise raise)
{
    double initial = recipe.face.jaw_open;
    if (!(initial >= 0 && initial <= 1))
        throw std::invalid_argument("jaw opening outside [0,1]");
    auto pose = recipe;
    pose.detailed = true;
    pose.face.jaw_open = 0;
    auto neutral = build_character(pose);
    pose.face.jaw_open = 1;
    auto open = build_character(pose);
    emit_glb(neutral, os, {{&open, "jawOpen", initial}}, grip, raise);
}
void write_blink_glb(const BodyRecipe &recipe, std::ostream &os, bool jaw, Grip grip, bool smile, bool brows,
                     ArmRaise raise)
{
    const auto &f = recipe.face;
    if (!(f.left_open >= 0 && f.left_open <= 1 && f.right_open >= 0 && f.right_open <= 1 &&
          f.left_brow >= 0 && f.left_brow <= 1 && f.right_brow >= 0 && f.right_brow <= 1 &&
          f.jaw_open >= 0 && f.jaw_open <= 1 && f.smile >= 0 && f.smile <= 1 &&
          f.smile_squint >= 0 && f.smile_squint <= 1))
        throw std::invalid_argument("face weights outside [0,1]");
    auto pose = recipe;
    pose.face.eye_joints = true;
    // Bake narrowing into the initial blink weights only. Including it
    // in mouthSmile would cross the lid margins at full blink.
    pose.face.smile_squint = 0;
    if (smile)
        pose.face.smile = 0;
    if (brows)
        pose.face.left_brow = pose.face.right_brow = 0;
    pose.face.left_open = pose.face.right_open = 1;
    if (jaw)
        pose.face.jaw_open = 0;
    const auto rest = pose;
    auto neutral = build_character(pose);
    auto blink = pose;
    blink.face.left_open = blink.face.right_open = 0;
    auto closed = build_character(blink);
    Character open;
    std::vector<Morph> targets;
    if (jaw)
    {
        pose.face.jaw_open = 1;
        open = build_character(pose);
        targets.push_back({&open, "jawOpen", f.jaw_open});
    }
    targets.push_back({&closed, "eyeBlinkLeft", 1 - f.lid_open(true), 1});
    targets.push_back({&closed, "eyeBlinkRight", 1 - f.lid_open(false), -1});
    Character smiling;
    if (smile)
    {
        pose.face.smile = 1;
        if (jaw)
            pose.face.jaw_open = 0;
        smiling = build_character(pose);
        targets.push_back({&smiling, "mouthSmile", f.smile});
    }
    Character raised;
    if (brows)
    {
        auto up = rest;
        up.face.left_brow = up.face.right_brow = 1;
        raised = build_character(up);
        targets.push_back({&raised, "browUpLeft", f.left_brow, 1});
        targets.push_back({&raised, "browUpRight", f.right_brow, -1});
    }
    emit_glb(neutral, os, targets, grip, raise);
}
} // namespace avatelier
