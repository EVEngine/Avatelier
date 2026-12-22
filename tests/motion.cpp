#include "avatelier/pose/motion.hpp"
#include "avatelier/body/shoulder.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace avatelier;
void check(bool ok, const char *why)
{
    if (!ok)
        throw std::runtime_error(why);
}
double dist(PointMm a, PointMm b)
{
    return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}
const AnatomyPart &get(const std::vector<AnatomyPart> &parts, std::string name)
{
    for (auto &p : parts)
        if (p.name == name)
            return p;
    throw std::runtime_error(name);
}
int main()
try
{
    MotionRig rig({});
    auto rest = rig.solve();
    auto at = [&](std::string k) { return rest.skeleton.at(k).world_mm; };
    auto bind = anatomy_geometry({});
    auto neutral = rig.geometry(rest, false);
    for (auto &p : bind)
        check(p.xyz == get(neutral, p.name).xyz, "neutral mismatch");
    for (const auto &h : rig.muscle_contacts(rest, true))
    {
        if (h.first.starts_with("supraspinatus."))
            check(!h.crossing_faces && h.depth_mm < .001, "cuff bind path");
        if (h.first.starts_with("trapezius_"))
        {
            check(h.depth_mm < .5, "trapezius bind bed");
            if (h.second.starts_with("acromion.") || h.second.starts_with("clavicle."))
                check(!h.crossing_faces, "upper trapezius insertion");
        }
    }
    MotionRequest r;
    r.pose = {{"lift.L", 58}, {"elbow.L", 55}, {"pronation.L", 15}, {"hip.R", 45},
              {"knee.R", 65}, {"grip.L", .7},  {"ankle.L", 200}};
    auto o = rig.solve(r);
    check(o.pose.at("ankle.L") == 30, "limits");
    auto a = rig.geometry(o, false), b = rig.geometry(o, true);
    for (auto &m : a)
        if (m.tissue != Tissue::bone)
            check(m.xyz == get(b, m.name).xyz, "attachment mismatch");
    for (auto &m : bind)
        if (m.tissue != Tissue::bone)
        {
            auto [start, end] = rig.attachment_frames(m.name);
            auto &posed = get(a, m.name);
            auto vertex = [](const AnatomyPart &part, size_t i) {
                return PointMm{1000. * part.xyz[i], 1000. * part.xyz[i + 1], 1000. * part.xyz[i + 2]};
            };
            for (size_t i : {size_t(0), m.xyz.size() - 3})
                check(dist(o.frames.at(i ? end : start).apply(vertex(m, i)), vertex(posed, i)) < .001,
                      "attachment drift");
        }
    auto leg = leg_joint_geometry({}, Side::right, 45, 65);
    for (auto &m : leg)
    {
        auto &v = get(a, m.name).xyz;
        for (size_t i = 0; i < v.size(); i++)
            check(std::abs(v[i] - m.xyz[i]) < 1e-6, "leg regression");
    }
    auto shoulder = shoulder_pose(rest.skeleton, Side::left, 58);
    fit_scapula(shoulder, Side::left, bind, 1);
    check(dist(o.skeleton.at("elbow.L").world_mm, shoulder.arm(at("elbow.L"))) < 1e-5, "blade");
    MotionRequest ik;
    ik.targets = {{"wrist.L", at("wrist.L"), o.skeleton.at("wrist.L").world_mm}};
    ik.free_axes = {"lift.L", "elbow.L", "reach.L", "root.y", "ankle.R", "ankle.L"};
    ik.pose = {{"root.y", 30}, {"ankle.L", 5}};
    ik.planted = {Side::left, Side::right};
    ik.balance = true;
    auto solved = rig.solve(ik);
    std::cout << "ik " << solved.target_error_mm << " floor " << solved.floor_error_mm << " balance "
              << solved.imbalance_mm << std::endl;
    check(solved.target_error_mm < 1 && solved.floor_error_mm < 1 && solved.imbalance_mm < 1, "ik");
    MotionRequest single;
    single.planted = {Side::left};
    single.balance = true;
    single.pose = {{"knee.R", 40}, {"hip.R", 30}};
    single.free_axes = {"root.x", "root.y", "abduct.L", "invert.L", "spine.roll"};
    auto standing = rig.solve(single);
    std::cout << "single support " << standing.floor_error_mm << " imbalance " << standing.imbalance_mm << std::endl;
    check(standing.imbalance_mm < 1 && standing.floor_error_mm < 1, "single support");
    MotionRequest impossible;
    impossible.targets = {{"wrist.L", at("wrist.L"), {5000, 5000, 0}}};
    impossible.free_axes = {"elbow.L"};
    check(rig.solve(impossible).target_error_mm > 1000, "unreachable target");
    MotionRequest contact;
    contact.pose = {{"abduct.L", -12}};
    contact.contacts = {{"tibia.L", "tibia.R"}, {"femur.L", "femur.R"}};
    auto corrected = rig.solve(contact);
    std::cout << "contact " << corrected.contact_correction << std::endl;
    for (auto &[k, v] : corrected.penetration_mm)
        check(v <= .101, "penetration");
    check(corrected.contact_correction > 0, "contact inactive");
    contact.contacts.clear();
    contact.pose["lift.R"] = 75;
    contact.automatic = AutoContact::audit;
    auto audit = rig.solve(contact);
    check(audit.contact_correction == 0 && audit.pose.at("abduct.L") == -12, "audit changed pose");
    auto blocked = [](const ContactHit &h) { return !h.joint && h.depth_mm > h.bind_mm + .1; };
    check(std::any_of(audit.contacts_after.begin(), audit.contacts_after.end(), blocked), "missed automatic pair");
    contact.automatic = AutoContact::resolve;
    auto resolved = rig.solve(contact);
    check(resolved.contact_correction > 0 && resolved.pose.at("lift.R") == 75, "unrelated limb changed");
    check(std::none_of(resolved.contacts_after.begin(), resolved.contacts_after.end(), blocked),
          "unresolved self contact");
    check(rig.attachment_frames("piriformis.L") == std::pair<std::string, std::string>{"pelvis", "hip.L"},
          "hip binding");
    check(rig.attachment_frames("teres_major.R") == std::pair<std::string, std::string>{"scapula.R", "shoulder.R"},
          "teres binding");
    MotionRequest overhead;
    overhead.pose = {{"lift.L", 150}, {"elbow.L", 100}, {"pronation.L", 75}};
    auto high = rig.solve(overhead);
    check(high.contact_correction == 0, "lift truncated");
    for (auto &h : rig.muscle_contacts(high))
        if (h.first == "teres_major.L" && h.second == "humerus.L")
            check(h.depth_mm - h.bind_mm < 5, "shoulder routing");
    for (auto side : {std::string(".L"), std::string(".R")})
    {
        auto &tendon = get(a, "elbow_tendon" + side);
        for (auto name : {"biceps_short", "biceps_long"})
        {
            const auto &v = get(a, name + side).xyz;
            for (int k = 0; k < 3; ++k)
                check(std::abs(v[v.size() - 3 + k] - tendon.xyz[k]) < 1e-6, "distal pulley gap");
        }
        for (auto name : {"supraspinatus", "infraspinatus", "teres_minor", "subscapularis"})
        {
            auto frames = rig.attachment_frames(name + side);
            check(frames.first == "scapula" + side && frames.second == "shoulder" + side, "cuff attachment");
        }
        const AnatomyPart *prev = nullptr;
        for (auto name : {"trapezius_upper", "trapezius_middle", "trapezius_lower"})
        {
            auto &sheet = get(a, name + side);
            auto w = sheet.sheetColumns;
            if (prev)
                for (size_t j = 0; j < sheet.xyz.size(); j += 3 * w)
                    for (int k = 0; k < 3; ++k)
                        check(std::abs(sheet.xyz[j + k] - prev->xyz[j + 3 * (w - 1) + k]) < 1e-6, "trapezius seam");
            prev = &sheet;
        }
    }
    MotionState s;
    s.pose = {{"elbow.L", 25}};
    MuscleMotor motor{"biceps_short.L", "elbow.L", .6, 200, .1};
    auto driven = rig.step(s, {}, std::span(&motor, 1), 1. / 60);
    std::cout << "torque " << s.torque_nm.at("elbow.L") << " flexion " << s.pose.at("elbow.L") << std::endl;
    check(s.pose.at("elbow.L") > 25, "motor sign");
    for (int i = 0; i < 15; ++i)
        rig.step(s, {}, std::span(&motor, 1), 1. / 60);
    check(s.pose.at("elbow.L") > driven.pose.at("elbow.L"), "integration");
    std::cout << "16 frames " << s.pose.at("elbow.L") << std::endl;
    BodyRecipe altered;
    altered.legs = {.85, 1.15};
    altered.foot.width = 1.1;
    altered.foot.length = .95;
    MotionRig variable(altered);
    auto varied = variable.solve(single);
    check(varied.floor_error_mm < 1 && varied.imbalance_mm < 1, "variable dimensions");
    auto skin = build_character({});
    auto loaded = rig.muscles(skin, high, {{"supraspinatus.L", .65}, {"infraspinatus.L", .4}});
    std::cout << "passive " << loaded.passive_solids << " displacement " << loaded.passive_displacement_mm
              << " loaded overhead spheres " << loaded.interior_spheres << " bone " << loaded.bone_sphere_contacts
              << " muscle " << loaded.muscle_sphere_contacts << " volume " << loaded.max_volume_error << " local "
              << loaded.mean_local_error << " surface " << loaded.peak_contact_mm << " gaps "
              << loaded.peak_bone_sphere_mm << " " << loaded.peak_muscle_sphere_mm << std::endl;
    check(loaded.interior_spheres == 816 && !loaded.inversions && loaded.max_volume_error < .02 &&
              loaded.mean_local_error < .05,
          "loaded cuff");
    auto muscles = rig.muscles(skin, driven, {{motor.muscle, motor.activation}});
    std::cout << "inversions " << muscles.inversions << std::endl;
    check(!muscles.inversions && muscles.solids > 0, "muscles");
}
catch (std::exception &e)
{
    std::cerr << e.what() << std::endl;
    return 1;
}
