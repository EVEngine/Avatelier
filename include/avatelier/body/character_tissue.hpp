/** @file
 * @ingroup physiology
 * @brief Character deformation driven by tissue fields.
 */
#pragma once
#include "avatelier/body/character.hpp"
#include "avatelier/body/soft_tissue.hpp"
namespace avatelier
{
/// Local two-layer refinement of selected character triangles. Original vertices precede subdivision
/// vertices in the patch.
/// Render the refined mesh in place of sourceFaces to avoid drawing both surfaces.
struct CharacterPatch
{
    std::vector<int> sourceFaces, originals;
    std::vector<TissuePoint> outer, inner;
    std::vector<SoftTissue::Face> faces;
    std::vector<int> boundary;
    /// Create an independent solver with pinned patch boundaries. Prestrain is the fraction of bind
    /// length available for shortening before slack.
    /// @param prestrain Fractional shortening before slack, in [0,1).
    /// @return A newly initialized solver independent of the patch.
    SoftTissue solver(double prestrain = .08) const;
    /// Write solved outer positions back to the corresponding original vertices and update shading. Use
    /// the same topology that produced the patch.
    /// @param body Character with the original vertex mapping.
    /// @param state Solved patch with matching faces.
    void apply(Character &body, const SoftTissue &state) const;
};
/// Select front-facing skin around center and refine it locally. Center and radius use centimetres.
/// Invalid settings or an empty selection throw std::invalid_argument.
/// @param body Source skin and normals.
/// @param center Patch centre in cm.
/// @param radius Positive selection radius in cm.
/// @param subdivisions Refinement passes from 0 to 4.
/// @return Local topology with source indices and pinned boundary.
CharacterPatch contact_patch(const Character &body, TissuePoint center, double radius, int subdivisions = 2);
/// Persistent local contact solver for a fixed character pose. Rebuild the patch when changing its
/// reference pose.
class CharacterContact
{
  public:
    /// Take ownership of the refined patch and initialize its membrane with the specified fractional
    /// prestrain.
    /// @param patch Patch transferred to the solver.
    /// @param prestrain Initial fractional membrane strain in [0,1).
    explicit CharacterContact(CharacterPatch patch, double prestrain = .08);
    /// Advance dt seconds and write back to body. Supply capsule end positions and whole-frame
    /// translation in cm even when using multiple substeps.
    /// @param body Matching character receiving the updated positions.
    /// @param dt Frame duration in seconds.
    /// @param contacts Capsules at the end of the frame.
    /// @param substeps Positive subdivision count keeping each interval at most 1/30 second.
    void step(Character &body, double dt, std::span<const TissueCapsule> contacts = {}, int substeps = 1);
    /// Borrow the solver for inspecting the refined mesh and particle velocities. Its state changes on
    /// each step().
    /// @return A reference valid while the owning contact object exists.
    const SoftTissue &detail() const
    {
        return tissue;
    }

  private:
    CharacterPatch patch;
    SoftTissue tissue;
};
} // namespace avatelier
