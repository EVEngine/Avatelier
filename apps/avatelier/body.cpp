#include "commands.hpp"
#include "avatelier/body/character.hpp"
#include "parse_number.hpp"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <CLI11.hpp>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>
namespace {
const char body_usage[] =
    "usage: avatelier body [--preset male|female] [height shoulder chest waist hip] "
    "[--age toddler|child|teen|adult|senior] [--style natural|anime|heroic|chibi] "
    "[--heads n] [--height mm] [--leg-fraction ratio] [--head-width scale] [--body-width scale] "
    "[--hand width length thickness] [--scapulae] [--shoulder-slide | --slide-targets] [--left-arm upperScale "
    "forearmScale muscleMM tendonMM fatMM] [--right-arm ...] [--legs thighScale shinScale] "
    "[--muscle name scale] [--fat region mm] [--definition gain] [--foot length width arch] [--fingers] [--toes] [--grip left right] [--arm-raise left right] [--detailed] [--brows left right] [--brow-targets] [--smile amount] [--smile-squint fraction] [--smile-target] [--blink-targets] [--jaw-target] [--jaw open] [--tongue lift] [--eyelids left right] [--eye-rig] [--gaze yaw pitch] [--focus mm] [--buzz-cut] [--face-colors] [--face-shape brow cheeks jaw chin] [--nose-width bridge alae] [--face spacing eyes nose mouth] [--cage | --quads | --surface | --fat-map | --glb file | "
    "--skeleton | --layer "
    "bones|collision|muscles|tendons|anatomy]\n";
bool decode(const std::string &text, double &value) { return parse_number(text.c_str(), value); }
bool group(const std::vector<std::string> &fields, std::size_t count, std::vector<double> &values)
{
    values.clear();
    if (fields.empty())
        return true;
    if (fields.size() != count)
        return false;
    for (const auto &field : fields)
    {
        double value;
        if (!decode(field, value))
            return false;
        values.push_back(value);
    }
    return true;
}
bool positive(const std::string &text, double &slot)
{
    return text.empty() || (decode(text, slot) && slot > 0);
}
}
int run_body(int argc, char **argv)
{
    avatelier::BodyRecipe recipe;
    auto &d = recipe.dimensions;
    avatelier::Grip grip;
    avatelier::ArmRaise raise;
    bool hasRaise = false;
    bool hasGrip = false;
    bool jawSpecified = false, browTargets = false, smileTarget = false, blinkTargets = false, jawTarget = false, fatMap = false, quads = false, cage = false;
    bool dump = false, surface = false;
    std::string glb;
    std::string layer;
    std::string preset, age, style, heads, leg_fraction, proportion_height, head_width, body_width;
    std::string smile_squint, smile, jaw, tongue, focus, definition;
    std::vector<std::string> measurements, hand, foot, arm_raise, grip_args, brows, face_shape, nose_width, face, gaze,
        eyelids, left_arm, right_arm, legs, muscle, fat;
    bool fat_map = false, scapulae = false, toes = false, fingers = false, slide_targets = false, shoulder_slide = false;
    bool brow_targets = false, smile_target_flag = false, blink_targets = false, jaw_target = false, eye_rig = false;
    bool buzz_cut = false, eye_colors = false, detailed = false, cage_flag = false, quads_flag = false;
    bool surface_flag = false, skeleton = false;
    CLI::App app{"body"};
    app.allow_windows_style_options(false);
    app.add_option("--preset", preset);
    app.add_option("measurements", measurements)->expected(0, 5);
    app.add_option("--age", age);
    app.add_option("--style", style);
    app.add_option("--heads", heads);
    app.add_option("--leg-fraction", leg_fraction);
    app.add_option("--height", proportion_height);
    app.add_option("--head-width", head_width);
    app.add_option("--body-width", body_width);
    app.add_option("--hand", hand)->type_size(3)->expected(0, 1);
    app.add_option("--foot", foot)->type_size(3)->expected(0, 1);
    app.add_option("--arm-raise", arm_raise)->type_size(2)->expected(0, 1);
    app.add_option("--grip", grip_args)->type_size(2)->expected(0, 1);
    app.add_option("--brows", brows)->type_size(2)->expected(0, 1);
    app.add_option("--smile-squint", smile_squint);
    app.add_option("--smile", smile);
    app.add_option("--jaw", jaw);
    app.add_option("--tongue", tongue);
    app.add_option("--focus", focus);
    app.add_option("--gaze", gaze)->type_size(2)->expected(0, 1);
    app.add_option("--eyelids", eyelids)->type_size(2)->expected(0, 1);
    app.add_option("--face-shape", face_shape)->type_size(4)->expected(0, 1);
    app.add_option("--nose-width", nose_width)->type_size(2)->expected(0, 1);
    app.add_option("--face", face)->type_size(4)->expected(0, 1);
    app.add_option("--glb", glb);
    app.add_option("--muscle", muscle)->type_size(2)->expected(0, -1);
    app.add_option("--fat", fat)->type_size(2)->expected(0, -1);
    app.add_option("--layer", layer);
    app.add_option("--definition", definition);
    app.add_option("--legs", legs)->type_size(2)->expected(0, 1);
    app.add_option("--left-arm", left_arm)->type_size(5)->expected(0, 1);
    app.add_option("--right-arm", right_arm)->type_size(5)->expected(0, 1);
    app.add_flag("--fat-map", fat_map);
    app.add_flag("--scapulae", scapulae);
    app.add_flag("--toes", toes);
    app.add_flag("--fingers", fingers);
    app.add_flag("--slide-targets", slide_targets);
    app.add_flag("--shoulder-slide", shoulder_slide);
    app.add_flag("--brow-targets", brow_targets);
    app.add_flag("--smile-target", smile_target_flag);
    app.add_flag("--blink-targets", blink_targets);
    app.add_flag("--jaw-target", jaw_target);
    app.add_flag("--eye-rig", eye_rig);
    app.add_flag("--buzz-cut", buzz_cut);
    app.add_flag("--eye-colors,--face-colors", eye_colors);
    app.add_flag("--detailed", detailed);
    app.add_flag("--cage", cage_flag);
    app.add_flag("--quads", quads_flag);
    app.add_flag("--surface", surface_flag);
    app.add_flag("--skeleton", skeleton);
    try
    {
        app.parse(argc, argv);
    }
    catch (const CLI::ParseError &)
    {
        std::cerr << body_usage;
        return 2;
    }
    if (!preset.empty())
    {
        if (preset == "male")
            recipe = avatelier::male_recipe();
        else if (preset == "female")
            recipe = avatelier::female_recipe();
        else
        {
            std::cerr << "expected --preset male or --preset female\n";
            return 2;
        }
    }
    auto &p = recipe.proportions;
    if (!measurements.empty())
    {
        std::vector<double> values;
        if (!group(measurements, 5, values))
            return 2;
        d.height_mm = values[0];
        d.shoulder_mm = values[1];
        d.chest_mm = values[2];
        d.waist_mm = values[3];
        d.hip_mm = values[4];
    }
    if (!age.empty())
    {
        using avatelier::Age;
        if (age == "toddler") p.age = Age::toddler;
        else if (age == "child") p.age = Age::child;
        else if (age == "teen") p.age = Age::teen;
        else if (age == "adult") p.age = Age::adult;
        else if (age == "senior") p.age = Age::senior;
        else return 2;
    }
    if (!style.empty())
    {
        using avatelier::Style;
        if (style == "natural") p.style = Style::natural;
        else if (style == "anime") p.style = Style::anime;
        else if (style == "heroic") p.style = Style::heroic;
        else if (style == "chibi") p.style = Style::chibi;
        else return 2;
    }
    if (!positive(heads, p.heads) || !positive(leg_fraction, p.leg_fraction) || !positive(proportion_height, p.height_mm) ||
        !positive(head_width, p.head_width) || !positive(body_width, p.body_width))
        return 2;
    if (fat_map)
        fatMap = surface = true;
    {
        std::vector<double> values;
        if (!group(hand, 3, values))
            return 2;
        if (!values.empty())
        {
            recipe.hand.width = values[0];
            recipe.hand.length = values[1];
            recipe.hand.thickness = values[2];
        }
        if (!group(foot, 3, values))
            return 2;
        if (!values.empty())
        {
            recipe.foot.length = values[0];
            recipe.foot.width = values[1];
            recipe.foot.arch = values[2];
        }
    }
    if (scapulae)
        recipe.scapula_joints = true;
    if (toes)
        recipe.toe_joints = true;
    if (fingers)
        recipe.finger_joints = true;
    if (slide_targets)
        raise.slide_targets = true;
    if (shoulder_slide)
        raise.slide = true;
    {
        std::vector<double> values;
        if (!group(arm_raise, 2, values))
            return 2;
        if (!values.empty())
        {
            if (!(values[0] >= 0 && values[0] <= 150 && values[1] >= 0 && values[1] <= 150))
                return 2;
            raise.left = values[0];
            raise.right = values[1];
            hasRaise = true;
        }
        if (!group(grip_args, 2, values))
            return 2;
        if (!values.empty())
        {
            if (!(values[0] >= 0 && values[0] <= 1 && values[1] >= 0 && values[1] <= 1))
                return 2;
            grip.left = values[0];
            grip.right = values[1];
            hasGrip = recipe.finger_joints = true;
        }
        if (!group(brows, 2, values))
            return 2;
        if (!values.empty())
        {
            recipe.face.left_brow = values[0];
            recipe.face.right_brow = values[1];
            recipe.detailed = true;
        }
    }
    if (!smile_squint.empty() && !decode(smile_squint, recipe.face.smile_squint))
        return 2;
    if (!smile.empty())
    {
        if (!decode(smile, recipe.face.smile))
            return 2;
        recipe.detailed = true;
    }
    if (brow_targets)
        browTargets = blinkTargets = recipe.face.eye_joints = recipe.detailed = true;
    if (smile_target_flag)
        smileTarget = blinkTargets = recipe.face.eye_joints = recipe.detailed = true;
    if (blink_targets)
        blinkTargets = recipe.face.eye_joints = recipe.detailed = true;
    if (jaw_target)
        jawTarget = true;
    if (!jaw.empty())
    {
        if (!decode(jaw, recipe.face.jaw_open))
            return 2;
        jawSpecified = true;
    }
    if (eye_rig)
        recipe.face.eye_joints = recipe.detailed = true;
    if (!focus.empty())
    {
        if (!decode(focus, recipe.face.focus_mm))
            return 2;
        recipe.face.eye_joints = recipe.detailed = true;
    }
    {
        std::vector<double> values;
        if (!group(gaze, 2, values))
            return 2;
        if (!values.empty())
        {
            recipe.face.gaze_yaw = values[0];
            recipe.face.gaze_pitch = values[1];
            recipe.detailed = true;
        }
        if (!group(eyelids, 2, values))
            return 2;
        if (!values.empty())
        {
            recipe.face.left_open = values[0];
            recipe.face.right_open = values[1];
            recipe.detailed = true;
        }
    }
    if (!tongue.empty())
    {
        if (!decode(tongue, recipe.face.tongue_lift))
            return 2;
        recipe.detailed = true;
    }
    if (buzz_cut)
        recipe.face.buzz_cut = recipe.face.eye_colors = recipe.detailed = true;
    if (eye_colors)
        recipe.face.eye_colors = recipe.detailed = true;
    {
        std::vector<double> values;
        if (!group(face_shape, 4, values))
            return 2;
        if (!values.empty())
        {
            recipe.face.shape.brow = values[0];
            recipe.face.shape.cheeks = values[1];
            recipe.face.shape.jaw = values[2];
            recipe.face.shape.chin = values[3];
        }
        if (!group(nose_width, 2, values))
            return 2;
        if (!values.empty())
        {
            recipe.face.shape.bridge_width = values[0];
            recipe.face.shape.alar_width = values[1];
        }
        if (!group(face, 4, values))
            return 2;
        if (!values.empty())
        {
            recipe.face.eye_spacing = values[0];
            recipe.face.eye_width = values[1];
            recipe.face.nose_projection = values[2];
            recipe.face.mouth_width = values[3];
            recipe.detailed = true;
        }
    }
    if (detailed)
        recipe.detailed = true;
    if (cage_flag)
        cage = true;
    if (quads_flag)
        surface = quads = true;
    if (surface_flag)
        surface = true;
    if (!layer.empty() && layer != "collision" && layer != "bones" && layer != "muscles" && layer != "tendons" &&
        layer != "anatomy")
        return 2;
    if (skeleton)
        dump = true;
    if (!definition.empty() && !decode(definition, recipe.definition))
        return 2;
    {
        std::vector<double> values;
        if (!group(legs, 2, values))
            return 2;
        if (!values.empty())
        {
            recipe.legs.thigh_scale = values[0];
            recipe.legs.shin_scale = values[1];
        }
    }
    auto apply_arm = [](avatelier::ArmControls &arm, const std::vector<std::string> &fields) {
        std::vector<double> values;
        if (!group(fields, 5, values))
            return false;
        if (!values.empty())
        {
            arm.upper_scale = values[0];
            arm.forearm_scale = values[1];
            arm.muscle_mm = values[2];
            arm.tendon_mm = values[3];
            arm.fat_mm = values[4];
        }
        return true;
    };
    if (!apply_arm(recipe.left, left_arm) || !apply_arm(recipe.right, right_arm))
        return 2;
    if (muscle.size() % 2 || fat.size() % 2)
        return 2;
    for (std::size_t n = 0; n < muscle.size(); n += 2)
    {
        double value;
        if (!decode(muscle[n + 1], value))
            return 2;
        recipe.muscles[muscle[n]] = value;
    }
    for (std::size_t n = 0; n < fat.size(); n += 2)
    {
        double value;
        if (!decode(fat[n + 1], value))
            return 2;
        recipe.fat[fat[n]] = value;
    }
    try
    {
        if (jawSpecified && layer.empty())
            recipe.detailed = true;
        if (int(cage) + int(surface) + int(!glb.empty()) + int(dump) + int(!layer.empty()) > 1)
            return 2;
        if (raise.slide_targets && (raise.slide || glb.empty()))
            return 2;
        if (raise.slide && !raise.left && !raise.right)
            return 2;
        if ((jawTarget || blinkTargets || hasGrip || hasRaise) && glb.empty())
            return 2;
        if (cage)
        {
            if (recipe.detailed || !recipe.fat.empty() || !recipe.muscles.empty() || recipe.definition != 1)
                return 2;
            auto mesh = avatelier::control_cage(recipe);
            std::cout << std::setprecision(9);
            for (auto p : mesh.positions)
                std::cout << "v " << p[0] << " " << p[1] << " " << p[2] << "\n";
            for (auto [a,b,c,d] : mesh.quads)
                std::cout << "f " << a+1 << " " << b+1 << " " << c+1 << " " << d+1 << "\n";
            return std::cout ? 0 : 1;
        }
        if (recipe.face.eye_colors && glb.empty())
            return 2;
        if (surface || !glb.empty())
        {
            if (jawTarget || blinkTargets)
            {
                std::ostringstream bytes(std::ios::binary);
                if (blinkTargets)
                    avatelier::write_blink_glb(recipe, bytes, jawTarget, grip, smileTarget, browTargets, raise);
                else
                    avatelier::write_jaw_glb(recipe, bytes, grip, raise);
                std::ofstream file(glb, std::ios::binary);
                file << bytes.view();
                file.close();
                return file ? 0 : 1;
            }
            const auto m = avatelier::build_character(recipe);
            if (!glb.empty())
            {
                std::ofstream file(glb, std::ios::binary);
                if (!file)
                {
                    std::cerr << "cannot open GLB output\n";
                    return 1;
                }
                avatelier::write_glb(m, file, grip, raise);
                file.close();
                return file ? 0 : 1;
            }
            std::cout << std::setprecision(9);
            if (fatMap)
                for (auto value : m.fat_mm)
                    std::cout << "# fat_mm " << value << "\n";
            for (auto p : m.positions)
                std::cout << "v " << p[0] << " " << p[1] << " " << p[2] << "\n";
            if (quads)
            {
                for (auto [a,b,c,d] : m.quads)
                    std::cout << "f " << a+1 << " " << b+1 << " " << c+1 << " " << d+1 << "\n";
                return std::cout ? 0 : 1;
            }
            for (auto t : m.triangles)
                std::cout << "f " << t[0] + 1 << " " << t[1] + 1 << " " << t[2] + 1 << "\n";
            return std::cout ? 0 : 1;
        }
        const bool characterRig = dump && (recipe.scapula_joints || recipe.face.eye_joints);
        if ((!characterRig && recipe.detailed) || recipe.definition != 1 || !recipe.fat.empty() ||
            (!recipe.muscles.empty() && layer.empty()))
            return 2;
        if (!layer.empty())
        {
            if (dump)
                return 2;
            unsigned base = 1;
            std::cout << std::setprecision(9) << "# Avatelier anatomy, metres, Y up\n";
            bool display = layer == "bones" || layer == "anatomy";
            if (display)
                std::cout << "# Fitted and mirrored BodyParts3D 4.0, (C) The Database Center for Life Science, CC BY 4.0\n"
                             "# https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/README_e.html\n"
                             "# Ear bones adapted from OpenEar ZETA, Sieber et al. https://doi.org/10.5281/zenodo.1473724\n"
                             "# https://creativecommons.org/licenses/by/4.0/\n"
                             "# Coccyx adapted from Mint, CC0 https://mint.gg/free-3d-models/human-coccyx-tailbone\n";
            if (layer == "collision")
                layer = "bones";
            if (layer == "bones" || layer == "anatomy")
                std::cout << "# Skull, pelvis, femurs, tibias and fibulas adapted from BodyParts3D, (C) The Database Center for Life Science\n"
                             "# https://commons.wikimedia.org/wiki/File:BodyParts3D_Skull.stl\n"
                             "# https://commons.wikimedia.org/wiki/File:BodyParts3D_Femur.stl\n"
                             "# https://commons.wikimedia.org/wiki/File:BodyParts3D_Pelvis.stl\n"
                             "# https://commons.wikimedia.org/wiki/File:BodyParts3D_Tibia.stl\n"
                             "# https://commons.wikimedia.org/wiki/File:BodyParts3D_Fibula.stl\n"
                             "# Pelvis and lower legs segmented, fitted and mirrored\n"
                             "# Left femur mirrored, fitted and length-adjusted\n"
                             "# Segmented, simplified, resized and posed under CC BY-SA 2.1 Japan\n"
                             "# https://creativecommons.org/licenses/by-sa/2.1/jp/\n";
            auto parts = display ? avatelier::display_anatomy_geometry(recipe) : avatelier::anatomy_geometry(recipe);
            for (auto &part : parts)
            {
                auto group = part.tissue == avatelier::Tissue::bone     ? "bones"
                             : part.tissue == avatelier::Tissue::muscle ? "muscles"
                                                                        : "tendons";
                if (layer != "anatomy" && layer != group)
                    continue;
                std::cout << "o " << part.name << "\ng " << group << "\n";
                for (std::size_t j = 0; j < part.xyz.size(); j += 3)
                    std::cout << "v " << part.xyz[j] << " " << part.xyz[j + 1] << " " << part.xyz[j + 2] << "\n";
                for (auto t : part.triangles)
                    std::cout << "f " << base + t[0] << " " << base + t[1] << " " << base + t[2] << "\n";
                base += static_cast<unsigned>(part.xyz.size() / 3);
            }
            return std::cout ? 0 : 1;
        }
        auto snapshot = avatelier::evaluate_body(recipe);
        if (dump)
        {
            if (characterRig)
                snapshot.skeleton = avatelier::build_character(recipe).skeleton;
            auto point = [](avatelier::PointMm p) { std::cout << "[" << p.x << "," << p.y << "," << p.z << "]"; };
            std::cout << std::setprecision(12)
                      << "{\"schema\":1,\"unit\":\"mm\",\"up\":\"Y\",\"forward\":\"+Z\",\"joints\":[";
            bool first = true;
            for (const auto &j : snapshot.skeleton.joints)
            {
                if (!first)
                    std::cout << ",";
                first = false;
                std::cout << "{\"name\":\"" << j.name << "\",\"parent\":" << j.parent << ",\"local\":";
                point(j.local_mm);
                std::cout << ",\"world\":";
                point(j.world_mm);
                std::cout << "}";
            }
            std::cout << "]}\n";
            return std::cout ? 0 : 1;
        }
        const auto &m = snapshot.mesh;
        std::cout << std::setprecision(9) << "# Avatelier mannequin v1, metres, Y up\n";
        for (size_t i = 0; i < m.xyz.size(); i += 3)
            std::cout << "v " << m.xyz[i] << " " << m.xyz[i + 1] << " " << m.xyz[i + 2] << "\n";
        for (auto t : m.triangles)
            std::cout << "f " << t[0] + 1 << " " << t[1] + 1 << " " << t[2] + 1 << "\n";
        return std::cout ? 0 : 1;
    }
    catch (const std::invalid_argument &e)
    {
        std::cerr << e.what() << "\n";
        return 2;
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
