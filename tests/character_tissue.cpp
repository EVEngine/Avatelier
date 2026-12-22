#include "avatelier/body/character_tissue.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
using namespace avatelier;
int main()
{
    auto body = build_character({});
    double y = .1 * body.skeleton.at("lumbar").world_mm.y;
    auto patch = contact_patch(body, {0, y, 12}, 11, 2);
    auto baseline = patch.solver(), enhanced = patch.solver();
    double peak[2]{}, slide[2]{};
    for (int step = 0; step < 75; step++)
    {
        double x = std::max(0., (step - 35) * .03) - .6;
        TissuePoint p{x, y, 14.2 - std::min(step * .035, 1.15)};
        TissueCapsule s{p, p, 1.95, {step > 35 ? .03 : 0., 0, step < 33 ? -.035 : 0.}};
        for (int k = 0; k < 2; k++)
        {
            auto &state = k ? enhanced : baseline;
            if (k)
            {
                s.friction = .21;
                s.bulge = 1.15;
            }
            state.step(1. / 90, {&s, 1});
            for (size_t i = 0; i < patch.outer.size(); i++)
            {
                auto q = state.positions()[i], r = patch.outer[i];
                if (!(std::hypot(q.x - p.x, q.y - y, q.z - p.z) >= 1.95 - 1e-7))
                    return 1;
                peak[k] = std::max(peak[k], q.z - r.z);
                slide[k] = std::max(slide[k], q.x - r.x);
            }
        }
    }
    if (peak[1] <= peak[0] || slide[1] <= slide[0])
        return 2;
    for (int i : patch.boundary)
        if (enhanced.positions()[i].z != patch.outer[i].z)
            return 3;
    auto before = body.positions;
    patch.apply(body, enhanced);
    if (before == body.positions)
        return 4;
    for (int n = 0; n < 90; n++)
        enhanced.step(1. / 90);
    for (size_t i = 0; i < patch.outer.size(); i++)
    {
        auto p = enhanced.positions()[i], q = patch.outer[i];
        if (!(std::hypot(p.x - q.x, p.y - q.y, p.z - q.z) < .01))
            return 5;
    }
    auto original = build_character({});
    body = original;
    CharacterContact contact(patch);
    contact.step(body, 1. / 30, {}, 3);
    if (body.positions != original.positions)
        return 6;
    TissueCapsule probe{{0, y, 13.2}, {0, y, 13.2}, 1.95, {0, 0, -1}, .21, 1.15};
    contact.step(body, 1. / 30, {&probe, 1}, 3);
    if (body.positions == original.positions || body.normals == original.normals ||
        body.triangles != original.triangles)
        return 7;
    auto noLoad = patch.solver(0);
    double difference = 0;
    for (int i = 1; i <= 3; i++)
    {
        probe.a.z = probe.b.z = 14.2 - i / 3.;
        probe.motion.z = -1. / 3;
        noLoad.step(1. / 90, {&probe, 1});
    }
    for (size_t i = 0; i < patch.outer.size(); i++)
        difference = std::max(difference, std::abs(noLoad.positions()[i].z - contact.detail().positions()[i].z));
    if (!(difference > 1e-5))
        return 8;
    for (int i = 0; i < 30; i++)
        contact.step(body, 1. / 30, {}, 3);
    for (int i : patch.originals)
        for (int k = 0; k < 3; k++)
            if (!(std::abs(body.positions[i][k] - original.positions[i][k]) < 1e-5))
                return 9;
    try
    {
        patch.solver(1.);
        return 10;
    }
    catch (const std::invalid_argument &)
    {
    }
}
