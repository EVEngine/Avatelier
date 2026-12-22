#include "avatelier/body/body_physics.hpp"
#include "avatelier/body/body_layers.hpp"
#include "avatelier/body/body_rig.hpp"
#include <iostream>

using namespace avatelier;
static void check(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}
int main()
try
{
    BodyPhysics physics;
    BodyPose pose;
    pose.ids = {{0, 0, 0, 0}, {7, 0, 0, 0}};
    pose.weights = {{1, 0, 0, 0}, {1, 0, 0, 0}};
    physics.nodes = {{0, 0, {0, 0, 0}, {0, 0, 1}}, {1, 1, {0, 0, .1f}, {0, 0, -1}}};
    auto belly = physics.nodes[0], hand = physics.nodes[1];
    belly.abdomen = true;
    belly.normal = belly.n;
    hand.rest.x = .55f;
    check(physics.reserve(belly, hand, 1) == .007f, "missing abdominal compliance");
    belly.warm.z = -.014f;
    check(std::abs(physics.reserve(hand, belly, 1) - .002f) < 1e-6f, "compression feedback");
    hand.region = 3;
    check(physics.reserve(hand, belly, 1) == 0, "compliance leaked to leg");
    physics.source = {{0, 0, 0}, {0, 0, .1f}};
    physics.normals = {{0, 0, 1}, {0, 0, -1}};
    physics.blocks = {0};
    physics.owner = {0, 1};
    physics.seed(pose, 1.f / 60, 1);
    std::vector<Vec3> field = {{0, 0, .01f}, {0, 0, 0}};
    physics.setLayers(field);
    physics.seed(pose, 1.f / 60, 1);
    physics.publish(pose, false, [](int) {});
    check(physics.generation == 1 && std::abs(physics.point(0).z - .01f) < 1e-6, "layer applied twice");
    physics.setLayers(field);
    pose.palette[7][3].z = -.20f;
    physics.seed(pose, 1.f / 60, 1);
    physics.publish(pose, false, [](int) {});
    check(physics.swept && physics.count == 1 && std::abs(physics.advance[1] - .515f) < .001f &&
              physics.advance[3] == 1 && physics.meshResidual < .001f,
          "sweep ignored tissue or blocked another limb");
    pose.palette[7][3].z = 0;
    physics.seed(pose, 1.f / 60, 1);
    check(!physics.count && physics.fraction == 1, "contact did not release");
    bool rejected = false;
    try
    {
        physics.setLayers(std::span(field).first(1));
    }
    catch (const std::invalid_argument &)
    {
        rejected = true;
    }
    check(rejected, "accepted stale topology");
    physics.cut();
    BodyRig controls;
    int advances = 0;
    auto driver = [&](float) {
        ++advances;
        return std::span<const Vec3>{};
    };
    auto tick = [&](int mode) {
        return physics.step(pose, controls, [] {}, false, 1.f / 60, mode, driver, false, [](int) {});
    };
    tick(2);
    pose.palette[7][3].z = -.20f;
    tick(0);
    check(!physics.deformed && physics.contacts.empty(), "disabled surface stale");
    pose.palette[7][3].z = -.21f;
    auto sample = physics.sample(pose, 1, {0, 0, .1f}, {0, 0, -1});
    check(std::abs(sample.position.z + .1f) < 1.e-6, "published pose not immutable");
    tick(3);
    check(advances == 3 && physics.count == 1 && physics.deformed && physics.meshResidual < .001f,
          "toggle lost sweep or layer advanced twice");
    check(physics.sample(pose, 1, {}, {}).position == physics.point(1), "consumer surface mismatch");
    physics.cut();
    check(!physics.history && physics.nodes[1].velocity == glm::vec3(0), "cut retained old momentum");
    // Two adjacent proxy nodes share the interpolation kernel. Their movement
    // must be identical for broad phase, surface rendering and cloth queries.
    pose.palette[7] = glm::mat4(1);
    physics.nodes[1].rest = {.012f, 0, 0};
    physics.source[1] = {.012f, 0, 0};
    physics.nodes[0].neighbors = {1};
    physics.nodes[1].neighbors = {0};
    physics.step(pose, controls, [] {}, false, 1.f / 60, 2, [&](float) { return std::span(field); }, false, [](int) {});
    check(physics.nodes[0].p.z > 0 && physics.nodes[0].p.z < .01f, "layer not interpolated");
    for (int i = 0; i < 2; ++i)
        check(glm::distance(physics.nodes[i].p, physics.point(i)) < 1.e-6f, "collider and display disagree");
    auto recipe = female_recipe();
    auto bind = build_character(recipe);
    MotionRig rig(recipe);
    AnatomicalLayers layers(bind);
    MotionRequest request;
    request.automatic = AutoContact::off;
    auto frame = rig.solve(request);
    LayerStack preview;
    preview.enabled = false;
    BodyRig previewRig;
    previewRig.active = true;
    previewRig.rig = std::make_unique<AutoPose>(recipe);
    previewRig.result = frame;
    previewRig.contactPending = false;
    auto previewTick = [&] { return preview.advance(physics, pose, previewRig, .05f, true, true); };
    check(previewTick().empty(), "preview blocked during motion");
    auto deliver = [&] {
        std::promise<ProxyMuscles> done;
        preview.pendingSolve = done.get_future();
        preview.submitted = preview.revision;
        ProxyMuscles output;
        output.combined = field;
        done.set_value(std::move(output));
    };
    deliver();
    preview.invalidate();
    check(previewTick().empty(), "stale background result applied");
    deliver();
    check(std::abs(previewTick()[0][2] - field[0][2] * .2f) < 1e-7f, "preview blend");
    previewRig.contactPending = true;
    check(previewTick().empty(), "preview leaked across IK edit");
    auto result = layers.evaluate(rig, frame, {{"biceps_short.L", .35}}, 1. / 60);
    const auto raw = rig.skin(bind, frame);
    double peak = 0;
    unsigned index = 0;
    for (unsigned i = 0; i < raw.positions.size(); ++i)
    {
        auto d = glm::length(physics.vec(result.layers.skin.positions[i]) - physics.vec(raw.positions[i]));
        if (d > peak)
        {
            peak = d;
            index = i;
        }
    }
    check(peak > 0 && !result.inversions, "anatomical driver");
    auto mapped = layers.project(physics, std::array<unsigned, 2>{index, 0});
    physics.setLayers(mapped);
    check(std::abs(glm::length(physics.vec(physics.layers[0])) - peak) < 1e-6, "wrong tissue correspondence");
    std::cout << "Anatomical displacement m " << peak << "\n";
    return 0;
}
catch (const std::exception &e)
{
    std::cerr << e.what() << '\n';
    return 1;
}

