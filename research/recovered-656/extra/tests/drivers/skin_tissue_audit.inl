namespace
{
// Track the same material ring in every pose. RMS distance to its centroid
// is independent of rigid motion and remains defined at a folded joint.
struct MaterialRing
{
    std::vector<size_t> indices;
    explicit MaterialRing(const Character &bind, const std::string &joint)
    {
        auto center = bind.skeleton.at(joint).world_mm;
        for (size_t i = 0; i < bind.positions.size(); ++i)
        {
            auto p = mm(bind.positions[i]);
            if (std::abs(p.y - center.y) < 15 && std::hypot(p.x - center.x, p.z - center.z) < 90)
                indices.push_back(i);
        }
        if (indices.size() < 3)
            throw std::runtime_error("empty joint band " + joint);
    }
    double radius(const Character &mesh) const
    {
        Vec3 center{};
        for (auto i : indices)
            for (int k = 0; k < 3; ++k)
                center[k] += mesh.positions.at(i)[k] / indices.size();
        double sum = 0;
        for (auto i : indices)
        {
            auto d = sub(mesh.positions[i], center);
            sum += dot3(d, d);
        }
        return 1000 * std::sqrt(sum / indices.size());
    }
};

int skinTissueAudit(const MotionRig &rig, const Character &bind)
{
    MaterialRing elbow(bind, "elbow.L"), knee(bind, "knee.L");
    TissueHistory history;
    std::vector<Vec3> start;
    int status = 0;
    std::cout << "pose,elbow_rms_mm,knee_rms_mm,slide_mm,excess_mm,pinned_mm,skin_flips,tet_flips,return_mm\n";
    auto sample = [&](std::string name, Channels channels, bool continuous = false) {
        MotionRequest request;
        request.automatic = AutoContact::off;
        request.pose = channels;
        auto pose = rig.solve(request);
        for (auto &[axis, angle] : channels)
            if (std::abs(pose.pose.at(axis) - angle) > 1e-6)
                throw std::runtime_error("clamped audit pose " + name);
        auto carrier = rig.skin(bind, pose);
        auto result = rig.muscles(bind, pose, {}, continuous ? &history : nullptr);
        auto &skin = result.layers.skin;
        if (result.bones.empty() || result.muscles.empty() || skin.positions.size() != bind.positions.size())
            throw std::runtime_error("incomplete surface " + name);
        if (start.empty())
            start = skin.positions;
        double peak = 0, excess = 0, pinned = 0, drift = 0;
        for (size_t i = 0; i < skin.positions.size(); ++i)
        {
            auto v = result.skin_slide_mm.at(i);
            double slide = std::sqrt(dot3(v, v)), limit = result.slide_limit_mm.at(i);
            auto d = sub(skin.positions[i], start[i]);
            if (!std::isfinite(slide + limit + dot3(d, d)))
                throw std::runtime_error("nonfinite surface " + name);
            peak = std::max(peak, slide);
            excess = std::max(excess, slide - limit);
            if (limit == 0)
                pinned = std::max(pinned, slide);
            if (channels.empty())
                drift = std::max(drift, 1000 * std::sqrt(dot3(d, d)));
        }
        size_t flips = 0;
        for (auto f : bind.triangles)
            flips += dot3(normal(carrier.positions, f), normal(skin.positions, f)) < 0;
        std::cout << name << ',' << elbow.radius(skin) << ',' << knee.radius(skin) << ',' << peak << ',' << excess
                  << ',' << pinned << ',' << flips << ',' << result.inversions << ',' << drift << std::endl;
        if (flips || result.inversions || excess > 1e-5 || pinned > 1e-5 || drift > .01)
            status = 10;
    };
    sample("bind", {});
    for (std::string axis : {"elbow", "knee", "lift", "hip", "pronation"})
        for (int angle : {-75, 45, 75, 90, 120, 150})
        {
            if (axis == "pronation" ? std::abs(angle) != 75 :
                !(angle == 45 || angle == 90 || (angle == 120 && (axis == "elbow" || axis == "knee")) ||
                  (angle == 150 && axis == "lift")))
                continue;
            sample(axis + std::to_string(angle), {{axis + ".L", double(angle)}});
        }
    sample("start", {}, true);
    for (int i = 1; i < 8; ++i)
    {
        double t = std::sin(i * std::acos(-1.) / 4);
        sample("walk" + std::to_string(i), {{"reach.L", 20 * t}, {"reach.R", -20 * t},
               {"hip.L", -15 * t}, {"hip.R", 15 * t}, {"knee.L", std::max(0., 35 * t)},
               {"knee.R", std::max(0., -35 * t)}}, true);
    }
    sample("return", {}, true);
    return status;
}
} // namespace
