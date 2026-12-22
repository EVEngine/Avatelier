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
/// @param mesh Exclusive engine mesh with CPU morph data.
/// @param channel Morph channel to sample.
/// @param ring Ordered vertex indices on that mesh.
/// @param target_mm Requested length in mm.
/// @param tolerance_mm Absolute error allowance in mm.
/// @return Best sampled morph weight and measurement after restoration.
Fit fit_mesh_ring(eve::graphics::Mesh &mesh, const std::string &channel, Ring ring, double target_mm,
                  double tolerance_mm = 0.1);
} // namespace avatelier
