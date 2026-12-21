#include "avatelier/engine/evmesh.hpp"
#include "graphics/Mesh.h"
#include <cmath>
#include <stdexcept>
#include <vector>

namespace avatelier
{
Fit fit_mesh_ring(eve::graphics::Mesh &mesh, const std::string &channel, Ring ring, double target_mm,
                  double tolerance_mm)
{
    if (!mesh.hasMorphData() || !mesh.hasMorph(channel))
        throw std::invalid_argument("missing CPU morph channel");
    struct Restore
    {
        eve::graphics::Mesh &mesh;
        const std::string &name;
        float weight;
        ~Restore()
        {
            mesh.setMorphWeight(name, weight);
        }
    } restore{mesh, channel, mesh.getMorphWeight(channel)};
    std::vector<float> xyz, normals;
    auto fit = fit_channel(
        [&](double weight) {
            if (!mesh.setMorphWeight(channel, static_cast<float>(weight)))
                throw std::runtime_error("cannot set morph weight");
            mesh.computeMorphedPositions(xyz, normals);
            return circumference_mm(xyz, ring);
        },
        target_mm, tolerance_mm);
    // Mesh quantizes to float and skips tiny weight changes. Report the
    // effective weight and measure it once more before restoring the input.
    mesh.setMorphWeight(channel, static_cast<float>(fit.weight));
    fit.weight = mesh.getMorphWeight(channel);
    mesh.computeMorphedPositions(xyz, normals);
    fit.measured_mm = circumference_mm(xyz, ring);
    fit.residual_mm = fit.measured_mm - target_mm;
    if (std::abs(fit.residual_mm) <= tolerance_mm)
        fit.status = FitStatus::matched;
    else if (fit.status == FitStatus::matched)
        fit.status = FitStatus::precision_limit;
    return fit;
}
} // namespace avatelier
