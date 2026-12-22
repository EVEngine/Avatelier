/** @file
 * @ingroup physiology
 * @brief Character deformation driven by tissue fields.
 */
#pragma once
#include "avatelier/body/character.hpp"
#include "avatelier/body/soft_tissue.hpp"
namespace avatelier
{
// Detail mesh replaces sourceFaces for rendering; originals remain first in the patch.
struct CharacterPatch
{
    std::vector<int> sourceFaces, originals;
    std::vector<TissuePoint> outer, inner;
    std::vector<SoftTissue::Face> faces;
    std::vector<int> boundary;
    // Fraction of bind length available for shortening before the membrane goes slack.
    SoftTissue solver(double prestrain = .08) const;
    void apply(Character &body, const SoftTissue &state) const;
};
// Coordinates in cm. Select a front-facing patch around an anatomical landmark.
CharacterPatch contact_patch(const Character &body, TissuePoint center, double radius, int subdivisions = 2);
// Persistent contact state for a fixed pose. Build once, then advance and write back.
class CharacterContact
{
  public:
    explicit CharacterContact(CharacterPatch patch, double prestrain = .08);
    // Provide end-of-frame capsule positions and motion over the whole frame, in cm.
    void step(Character &body, double dt, std::span<const TissueCapsule> contacts = {}, int substeps = 1);
    const SoftTissue &detail() const
    {
        return tissue;
    }

  private:
    CharacterPatch patch;
    SoftTissue tissue;
};
} // namespace avatelier
