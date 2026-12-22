/** @file
 * @ingroup adapters
 * @brief Measurement fitting on an EVEngine mesh.
 */
#pragma once
#include "avatelier/body/body.hpp"
#include <string>
namespace eve::graphics
{
class Mesh;
}
namespace avatelier
{
/// Requires an exclusively borrowed, metre-scale mesh with CPU morph data.
/// Restores the original weight. The engine may mark its GPU data dirty.
Fit fit_mesh_ring(eve::graphics::Mesh &mesh, const std::string &channel, Ring ring, double target_mm,
                  double tolerance_mm = 0.1);
} // namespace avatelier
