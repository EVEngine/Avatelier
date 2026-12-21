#include "avatelier/body/shoulder.hpp"
#include "avatelier/body/slide.hpp"
#include <sstream>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace avatelier;
double distance(PointMm p, PointMm q)
{
    return std::hypot(p.x - q.x, p.y - q.y, p.z - q.z);
}
void check(bool ok, const char *what)
{
    if (!ok)
        throw std::runtime_error(what);
}
int main(int argc, char **argv)
try
{
    bool dump = argc == 2 && std::string(argv[1]) == "--trace";
    double maxDrift = 0, maxLength = 0;
    for (double height : {1750., 1550., 1880.})
    {
        BodyRecipe recipe;
        recipe.dimensions.height_mm = height;
        recipe.dimensions.shoulder_mm = height == 1750 ? 420 : height == 1550 ? 360 : 500;
        auto rig = evaluate_body(recipe).skeleton;
        for (auto side : {Side::left, Side::right})
        {
            std::string tag = side == Side::left ? ".L" : ".R";
            auto joint = rig.at("shoulder" + tag).world_mm, e = rig.at("elbow" + tag).world_mm,
                 w = rig.at("wrist" + tag).world_mm;
            auto prev = e;
            for (int deg = 0; deg <= 150; deg++)
            {
                auto pose = shoulder_pose(rig, side, deg);
                auto a = pose.rest, b = pose.frame;
                auto center = pose.arm(joint), elbow = pose.arm(e);
                double gap = distance(center, b.glenoid);
                check(gap < 1e-8, "glenoid gap");
                maxDrift = std::max(maxDrift, gap);
                auto length = [&](PointMm p, PointMm q, PointMm r, PointMm s) {
                    double error = std::abs(distance(p, q) - distance(r, s));
                    check(error < 1e-8, "bone length");
                    maxLength = std::max(error, maxLength);
                };
                length(joint, e, center, elbow);
                length(e, w, elbow, pose.arm(w));
                length(a.sternum, a.acromion, b.sternum, b.acromion);
                length(a.medial, a.inferior, b.medial, b.inferior);
                length(a.inferior, a.glenoid, b.inferior, b.glenoid);
                check(distance(pose.clavicle(a.acromion), pose.scapula(a.acromion)) < 1e-8, "AC gap");
                check(distance(elbow, prev) < 12, "jump");
                prev = elbow;
                if (height == 1750 && side == Side::left)
                {
                    if (dump)
                    {
                        std::cout << deg;
                        for (auto pt :
                             {a.glenoid, b.sternum, b.acromion, b.medial, b.inferior, b.glenoid, center, elbow})
                            std::cout << " " << pt.x << " " << pt.y << " " << pt.z;
                        std::cout << "\n";
                    }
                    else if (deg == 63 || deg == 90 || deg == 150)
                        std::cout << deg << " fixed_pivot_gap_mm=" << distance(joint, b.glenoid)
                                  << " current_mm=" << gap << "\n";
                }
            }
        }
        for (double bad : {-1., 151., std::numeric_limits<double>::quiet_NaN()})
        {
            try
            {
                shoulder_pose(rig, Side::left, bad);
                return 1;
            }
            catch (const std::invalid_argument &)
            {
            }
        }
    }
    auto bind = build_character({});
    {
        const auto zero = ArmRaise{}.slide_weights();
        for (auto w : zero)
            check(w == 0, "resting slide");
        for (size_t i = 0; i < ArmRaise::slide_angles.size(); ++i)
        {
            const auto hi = ArmRaise::slide_angles[i];
            const auto lo = i ? ArmRaise::slide_angles[i - 1] : 0.;
            const auto weights = ArmRaise{hi, (lo + hi) / 2}.slide_weights();
            for (size_t j = 0; j < weights.size() / 2; ++j)
            {
                check(weights[2*j] == (i == j ? 1 : 0), "left slide sample");
                check(weights[2*j+1] == (i == j || j + 1 == i ? .5 : 0), "right slide interpolation");
            }
        }
        std::ostringstream samples;
        write_glb(bind, samples, {}, {90, 45, false, true});
        auto bytes = samples.str();
        check(bytes.find("shoulderSlideRight150") != std::string::npos &&
              bytes.find("\"sparse\"") != std::string::npos, "missing sparse shoulder targets");
    }
    for (auto recipe : {male_recipe(), female_recipe()})
    {
        recipe.detailed = recipe.scapula_joints = true;
        recipe.proportions.height_mm = 1750;
        recipe.proportions.heads = 7.5;
        const auto body = build_character(recipe);
        const auto raised = pose_shoulders(body, 90, 40);
        const auto slid = scapular_slide(body, raised, {.6}, {40. / 150});
        std::vector<Vec3> sum(body.positions.size());
        std::vector<int> count(body.positions.size());
        for (auto f : body.triangles)
            for (int k = 0; k < 3; ++k)
            {
                auto i = f[k], j = f[(k+1)%3];
                ++count[i];
                for (int d = 0; d < 3; ++d)
                    sum[i][d] += slid.positions[j][d] - raised.positions[j][d];
            }
        // Detect alternating displacement at adjacent vertices even when
        // triangles remain valid. Retain meaningful travel on the raised side.
        int active = 0, rough = 0;
        double travel = 0;
        for (size_t i = 0; i < count.size(); ++i)
        {
            if (!count[i] || body.positions[i][0] <= 0)
                continue;
            double length2 = 0, error2 = 0;
            for (int d = 0; d < 3; ++d)
            {
                double step = slid.positions[i][d] - raised.positions[i][d];
                double error = step - sum[i][d] / count[i];
                length2 += step * step;
                error2 += error * error;
            }
            if (length2 > 1e-10)
            {
                ++active;
                travel += std::sqrt(length2);
                rough += error2 > 1e-8;
            }
        }
        check(active > 1000 && travel > .0007 * active, "insufficient dense slide");
        check(rough * 20 < active, "uneven dense slide");
    }
    for (bool blades : {false, true})
    {
        auto recipe = female_recipe();
        recipe.scapula_joints = blades;
        auto body = build_character(recipe);
        const auto posed = pose_shoulders(body, 90, 40);
        const auto expected = scapular_slide(body, posed, {.6}, {40. / 150});
        const auto target = shoulder_slide_target(body, 90, 40);
        const auto recovered = pose_shoulders(target, 90, 40);
        size_t affected = 0;
        for (size_t i = 0; i < body.positions.size(); ++i)
        {
            affected += target.positions[i] != body.positions[i];
            for (int k = 0; k < 3; ++k)
            {
                check(std::abs(recovered.positions[i][k] - expected.positions[i][k]) < 1e-6,
                      "shoulder slide position");
                check(std::abs(recovered.normals[i][k] - expected.normals[i][k]) < 1e-5,
                      "shoulder slide normal");
            }
        }
        check(affected > 20, "inactive shoulder slide");
        std::ostringstream stream;
        write_glb(body, stream, {}, {90, 40, true});
        check(stream.str().find("shoulderSlide") != std::string::npos, "missing shoulder slide morph");
    }
    check(pose_shoulders(bind, 0, 0).positions == bind.positions, "bind");
    auto left = pose_shoulders(bind, 90, 0), right = pose_shoulders(bind, 0, 90);
    for (size_t i = 0; i < bind.positions.size(); i++)
    {
        auto p = bind.positions[i];
        if (std::abs(p[0]) > .25f)
            check((p[0] > 0 ? right : left).positions[i] == p, "cross arm motion");
    }
    if (!dump)
        std::cout << "peak_gap_mm=" << maxDrift << " peak_length_error_mm=" << maxLength << "\n";
}
catch (const std::exception &e)
{
    std::cerr << e.what() << "\n";
    return 1;
}
